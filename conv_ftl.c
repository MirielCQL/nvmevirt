// SPDX-License-Identifier: GPL-2.0-only

#include <linux/vmalloc.h>
#include <linux/ktime.h>
#include <linux/mutex.h>
#include <linux/sched/clock.h>

#include "nvmev.h"
#include "conv_ftl.h"
#include "ftl.h"
#include "nvmev_log.h"

/* Kernel threads do not resolve relative paths against the source directory. */
#define GC_LOG_PATH "/home/miriel/myFiles/nvmevirt/result/gc.txt"

static DEFINE_MUTEX(gc_log_lock);
static bool gc_log_initialized;

/* Called once before I/O starts, including runs using another FTL. */
void conv_gc_log_init(void)
{
	int ret;

	mutex_lock(&gc_log_lock);
	ret = nvmev_log_file_clear(GC_LOG_PATH);
	gc_log_initialized = !ret;
	mutex_unlock(&gc_log_lock);

	if (ret)
		NVMEV_ERROR("Failed to clear GC log %s: %d; retry on first GC\n",
			    GC_LOG_PATH, ret);
}

/* One victim line per record; all times use the NAND model's clock, in ns. */
struct gc_stats {
	uint64_t valid_pages;
	uint64_t flash_reads;
	uint64_t flash_writes;
	struct ppa start_ppa;
	uint64_t start_ns;
	uint64_t end_ns;
	struct nvmev_latency_sample *latency;
};

static void record_gc(struct conv_ftl *conv_ftl, const struct gc_stats *stats)
{
	int ret;

	/* Retry a failed startup reset on the first record across all partitions. */
	mutex_lock(&gc_log_lock);
	if (gc_log_initialized)
		ret = NVMEV_LOG_FILE(GC_LOG_PATH,
			"GC, %u, %llu, %llu, %llu, %llu, 0x%016llx, %llu, %llu",
			conv_ftl->partition_id, conv_ftl->gc_count, stats->valid_pages,
			stats->flash_reads, stats->flash_writes, stats->start_ppa.ppa,
			stats->end_ns - stats->start_ns, stats->start_ns);
	else
		ret = NVMEV_LOG_FILE_RESET(GC_LOG_PATH,
			"GC, %u, %llu, %llu, %llu, %llu, 0x%016llx, %llu, %llu",
			conv_ftl->partition_id, conv_ftl->gc_count, stats->valid_pages,
			stats->flash_reads, stats->flash_writes, stats->start_ppa.ppa,
			stats->end_ns - stats->start_ns, stats->start_ns);
	if (!ret)
		gc_log_initialized = true;
	mutex_unlock(&gc_log_lock);

	if (ret)
		NVMEV_ERROR("Failed to log GC partition=%u count=%llu to %s: %d\n",
			    conv_ftl->partition_id, conv_ftl->gc_count, GC_LOG_PATH, ret);
}

static uint64_t gc_advance_nand(struct conv_ftl *conv_ftl, struct nand_cmd *cmd,
			      struct gc_stats *stats)
{
	uint64_t completed;

	/* Charge GC work to its triggering request, without counting another I/O. */
	cmd->latency = stats->latency;
	completed = ssd_advance_nand(conv_ftl->ssd, cmd);

	/* Count issued NAND commands, not mapping pages or NAND_NOP placeholders. */
	if (cmd->cmd == NAND_READ)
		stats->flash_reads++;
	else if (cmd->cmd == NAND_WRITE)
		stats->flash_writes++;

	/* Include erase and destination writes, even on LUNs outside the victim. */
	stats->end_ns = max(stats->end_ns, completed);
	return completed;
}

static inline bool last_pg_in_wordline(struct conv_ftl *conv_ftl, struct ppa *ppa)
{
	struct ssdparams *spp = &conv_ftl->ssd->sp;
	return (ppa->g.pg % spp->pgs_per_oneshotpg) == (spp->pgs_per_oneshotpg - 1);
}

static inline bool should_gc_high(struct conv_ftl *conv_ftl)
{
	return conv_ftl->lm.free_line_cnt <= conv_ftl->cp.gc_thres_lines_high;
}

static inline struct ppa get_maptbl_ent(struct conv_ftl *conv_ftl, uint64_t lpn)
{
	return conv_ftl->maptbl[lpn];
}

static inline void set_maptbl_ent(struct conv_ftl *conv_ftl, uint64_t lpn, struct ppa *ppa)
{
	NVMEV_ASSERT(lpn < conv_ftl->ssd->sp.tt_pgs);
	conv_ftl->maptbl[lpn] = *ppa;
}

static uint64_t ppa2pgidx(struct conv_ftl *conv_ftl, struct ppa *ppa)
{
	struct ssdparams *spp = &conv_ftl->ssd->sp;
	uint64_t pgidx;

	NVMEV_DEBUG_VERBOSE("%s: ch:%d, lun:%d, pl:%d, blk:%d, pg:%d\n", __func__,
			ppa->g.ch, ppa->g.lun, ppa->g.pl, ppa->g.blk, ppa->g.pg);

	pgidx = ppa->g.ch * spp->pgs_per_ch + ppa->g.lun * spp->pgs_per_lun +
		ppa->g.pl * spp->pgs_per_pl + ppa->g.blk * spp->pgs_per_blk + ppa->g.pg;

	NVMEV_ASSERT(pgidx < spp->tt_pgs);

	return pgidx;
}

static inline uint64_t get_rmap_ent(struct conv_ftl *conv_ftl, struct ppa *ppa)
{
	uint64_t pgidx = ppa2pgidx(conv_ftl, ppa);

	return conv_ftl->rmap[pgidx];
}

/* set rmap[page_no(ppa)] -> lpn */
static inline void set_rmap_ent(struct conv_ftl *conv_ftl, uint64_t lpn, struct ppa *ppa)
{
	uint64_t pgidx = ppa2pgidx(conv_ftl, ppa);

	conv_ftl->rmap[pgidx] = lpn;
}

static inline int victim_line_cmp_pri(pqueue_pri_t next, pqueue_pri_t curr)
{
	return (next > curr);
}

static inline pqueue_pri_t victim_line_get_pri(void *a)
{
	return ((struct line *)a)->vpc;
}

static inline void victim_line_set_pri(void *a, pqueue_pri_t pri)
{
	((struct line *)a)->vpc = pri;
}

static inline size_t victim_line_get_pos(void *a)
{
	return ((struct line *)a)->pos;
}

static inline void victim_line_set_pos(void *a, size_t pos)
{
	((struct line *)a)->pos = pos;
}

static inline void consume_write_credit(struct conv_ftl *conv_ftl)
{
	conv_ftl->wfc.write_credits--;
}

static void foreground_gc(struct conv_ftl *conv_ftl, struct nvmev_latency_sample *latency);

static inline void check_and_refill_write_credit(struct conv_ftl *conv_ftl,
						struct nvmev_latency_sample *latency)
{
	struct write_flow_control *wfc = &(conv_ftl->wfc);
	if (wfc->write_credits <= 0) {
		foreground_gc(conv_ftl, latency);

		wfc->write_credits += wfc->credits_to_refill;
	}
}

static int init_lines(struct conv_ftl *conv_ftl)
{
	struct ssdparams *spp = &conv_ftl->ssd->sp;
	struct line_mgmt *lm = &conv_ftl->lm;
	int i;

	lm->tt_lines = spp->blks_per_pl;
	NVMEV_ASSERT(lm->tt_lines == spp->tt_lines);
	lm->lines = vmalloc(array_size(sizeof(struct line), lm->tt_lines));
	if (!lm->lines)
		return -ENOMEM;

	INIT_LIST_HEAD(&lm->free_line_list);
	INIT_LIST_HEAD(&lm->full_line_list);

	lm->victim_line_pq = pqueue_init(spp->tt_lines, victim_line_cmp_pri, victim_line_get_pri,
					 victim_line_set_pri, victim_line_get_pos,
					 victim_line_set_pos);

	if (!lm->victim_line_pq)
		return -ENOMEM;

	lm->free_line_cnt = 0;
	for (i = 0; i < lm->tt_lines; i++) {
		lm->lines[i] = (struct line){
			.id = i,
			.ipc = 0,
			.vpc = 0,
			.pos = 0,
			.entry = LIST_HEAD_INIT(lm->lines[i].entry),
		};

		/* initialize all the lines as free lines */
		list_add_tail(&lm->lines[i].entry, &lm->free_line_list);
		lm->free_line_cnt++;
	}

	NVMEV_ASSERT(lm->free_line_cnt == lm->tt_lines);
	lm->victim_line_cnt = 0;
	lm->full_line_cnt = 0;
	return 0;
}

static void remove_lines(struct conv_ftl *conv_ftl)
{
	if (conv_ftl->lm.victim_line_pq)
		pqueue_free(conv_ftl->lm.victim_line_pq);
	vfree(conv_ftl->lm.lines);
}

static void init_write_flow_control(struct conv_ftl *conv_ftl)
{
	struct write_flow_control *wfc = &(conv_ftl->wfc);
	struct ssdparams *spp = &conv_ftl->ssd->sp;

	wfc->write_credits = spp->pgs_per_line;
	wfc->credits_to_refill = spp->pgs_per_line;
}

static inline void check_addr(int a, int max)
{
	NVMEV_ASSERT(a >= 0 && a < max);
}

static struct line *get_next_free_line(struct conv_ftl *conv_ftl)
{
	struct line_mgmt *lm = &conv_ftl->lm;
	struct line *curline = list_first_entry_or_null(&lm->free_line_list, struct line, entry);

	if (!curline) {
		NVMEV_ERROR("No free line left in VIRT !!!!\n");
		return NULL;
	}

	list_del_init(&curline->entry);
	lm->free_line_cnt--;
	NVMEV_DEBUG("%s: free_line_cnt %d\n", __func__, lm->free_line_cnt);
	return curline;
}

static struct write_pointer *__get_wp(struct conv_ftl *ftl, uint32_t io_type)
{
	if (io_type == USER_IO) {
		return &ftl->wp;
	} else if (io_type == GC_IO) {
		return &ftl->gc_wp;
	}

	NVMEV_ASSERT(0);
	return NULL;
}

static void prepare_write_pointer(struct conv_ftl *conv_ftl, uint32_t io_type)
{
	struct write_pointer *wp = __get_wp(conv_ftl, io_type);
	struct line *curline = get_next_free_line(conv_ftl);

	NVMEV_ASSERT(wp);
	NVMEV_ASSERT(curline);

	/* wp->curline is always our next-to-write super-block */
	*wp = (struct write_pointer){
		.curline = curline,
		.ch = 0,
		.lun = 0,
		.pg = 0,
		.blk = curline->id,
		.pl = 0,
	};
}

static void advance_write_pointer(struct conv_ftl *conv_ftl, uint32_t io_type)
{
	struct ssdparams *spp = &conv_ftl->ssd->sp;
	struct line_mgmt *lm = &conv_ftl->lm;
	struct write_pointer *wpp = __get_wp(conv_ftl, io_type);

	NVMEV_DEBUG_VERBOSE("current wpp: ch:%d, lun:%d, pl:%d, blk:%d, pg:%d\n",
			wpp->ch, wpp->lun, wpp->pl, wpp->blk, wpp->pg);

	check_addr(wpp->pg, spp->pgs_per_blk);
	wpp->pg++;
	if ((wpp->pg % spp->pgs_per_oneshotpg) != 0)
		goto out;

	wpp->pg -= spp->pgs_per_oneshotpg;
	check_addr(wpp->ch, spp->nchs);
	wpp->ch++;
	if (wpp->ch != spp->nchs)
		goto out;

	wpp->ch = 0;
	check_addr(wpp->lun, spp->luns_per_ch);
	wpp->lun++;
	/* in this case, we should go to next lun */
	if (wpp->lun != spp->luns_per_ch)
		goto out;

	wpp->lun = 0;
	/* go to next wordline in the block */
	wpp->pg += spp->pgs_per_oneshotpg;
	if (wpp->pg != spp->pgs_per_blk)
		goto out;

	wpp->pg = 0;
	/* move current line to {victim,full} line list */
	if (wpp->curline->vpc == spp->pgs_per_line) {
		/* all pgs are still valid, move to full line list */
		NVMEV_ASSERT(wpp->curline->ipc == 0);
		list_add_tail(&wpp->curline->entry, &lm->full_line_list);
		lm->full_line_cnt++;
		NVMEV_DEBUG_VERBOSE("wpp: move line to full_line_list\n");
	} else {
		NVMEV_DEBUG_VERBOSE("wpp: line is moved to victim list\n");
		NVMEV_ASSERT(wpp->curline->vpc >= 0 && wpp->curline->vpc < spp->pgs_per_line);
		/* there must be some invalid pages in this line */
		NVMEV_ASSERT(wpp->curline->ipc > 0);
		pqueue_insert(lm->victim_line_pq, wpp->curline);
		lm->victim_line_cnt++;
	}
	/* current line is used up, pick another empty line */
	check_addr(wpp->blk, spp->blks_per_pl);
	wpp->curline = get_next_free_line(conv_ftl);
	NVMEV_DEBUG_VERBOSE("wpp: got new clean line %d\n", wpp->curline->id);

	wpp->blk = wpp->curline->id;
	check_addr(wpp->blk, spp->blks_per_pl);

	/* make sure we are starting from page 0 in the super block */
	NVMEV_ASSERT(wpp->pg == 0);
	NVMEV_ASSERT(wpp->lun == 0);
	NVMEV_ASSERT(wpp->ch == 0);
	/* TODO: assume # of pl_per_lun is 1, fix later */
	NVMEV_ASSERT(wpp->pl == 0);
out:
	NVMEV_DEBUG_VERBOSE("advanced wpp: ch:%d, lun:%d, pl:%d, blk:%d, pg:%d (curline %d)\n",
			wpp->ch, wpp->lun, wpp->pl, wpp->blk, wpp->pg, wpp->curline->id);
}

static struct ppa get_new_page(struct conv_ftl *conv_ftl, uint32_t io_type)
{
	struct ppa ppa;
	struct write_pointer *wp = __get_wp(conv_ftl, io_type);

	ppa.ppa = 0;
	ppa.g.ch = wp->ch;
	ppa.g.lun = wp->lun;
	ppa.g.pg = wp->pg;
	ppa.g.blk = wp->blk;
	ppa.g.pl = wp->pl;

	NVMEV_ASSERT(ppa.g.pl == 0);

	return ppa;
}

static int init_maptbl(struct conv_ftl *conv_ftl)
{
	unsigned long i;
	struct ssdparams *spp = &conv_ftl->ssd->sp;

	conv_ftl->maptbl = vmalloc(array_size(sizeof(struct ppa), spp->tt_pgs));
	if (!conv_ftl->maptbl)
		return -ENOMEM;
	for (i = 0; i < spp->tt_pgs; i++) {
		conv_ftl->maptbl[i].ppa = UNMAPPED_PPA;
	}
	return 0;
}

static void remove_maptbl(struct conv_ftl *conv_ftl)
{
	vfree(conv_ftl->maptbl);
}

static int init_rmap(struct conv_ftl *conv_ftl)
{
	unsigned long i;
	struct ssdparams *spp = &conv_ftl->ssd->sp;

	conv_ftl->rmap = vmalloc(array_size(sizeof(uint64_t), spp->tt_pgs));
	if (!conv_ftl->rmap)
		return -ENOMEM;
	for (i = 0; i < spp->tt_pgs; i++) {
		conv_ftl->rmap[i] = INVALID_LPN;
	}
	return 0;
}

static void remove_rmap(struct conv_ftl *conv_ftl)
{
	vfree(conv_ftl->rmap);
}

static int conv_init_ftl(struct conv_ftl *conv_ftl, struct convparams *cpp, struct ssd *ssd,
			  uint32_t partition_id)
{
	/*copy convparams*/
	conv_ftl->cp = *cpp;

	conv_ftl->ssd = ssd;
	conv_ftl->partition_id = partition_id;
	conv_ftl->gc_count = 0;

	/* initialize maptbl */
	if (init_maptbl(conv_ftl))
		return -ENOMEM;

	/* initialize rmap */
	if (init_rmap(conv_ftl))
		return -ENOMEM;

	/* initialize all the lines */
	if (init_lines(conv_ftl))
		return -ENOMEM;

	/* initialize write pointer, this is how we allocate new pages for writes */
	prepare_write_pointer(conv_ftl, USER_IO);
	prepare_write_pointer(conv_ftl, GC_IO);

	init_write_flow_control(conv_ftl);

	NVMEV_INFO("Init FTL instance with %d channels (%ld pages)\n", conv_ftl->ssd->sp.nchs,
		   conv_ftl->ssd->sp.tt_pgs);

	return 0;
}

static void conv_remove_ftl(struct conv_ftl *conv_ftl)
{
	remove_lines(conv_ftl);
	remove_rmap(conv_ftl);
	remove_maptbl(conv_ftl);
}

static void conv_init_params(struct convparams *cpp)
{
	cpp->op_area_pcent = OP_AREA_PERCENT;
	cpp->gc_thres_lines_high = 2; /* Need only two lines.(host write, gc)*/
	cpp->enable_gc_delay = 1;
	cpp->pba_pcent = (int)((1 + cpp->op_area_pcent) * 100);
}

static int conv_init_namespace(struct nvmev_ns *ns,
			       const struct nvmev_ftl_init_args *args)
{
	u64 size = args->physical_size;
	u32 id = args->id, cpu_nr_dispatcher = args->cpu_nr_dispatcher;
	void *mapped_addr = args->mapped_addr;
	int err;
	struct ssdparams spp;
	struct convparams cpp;
	struct conv_ftl *conv_ftls;
	struct ssd *ssd;
	uint64_t logical_capacity;
	uint32_t i;
	const uint32_t nr_parts = SSD_PARTITIONS;

	err = ssd_init_params(&spp, size, nr_parts);
	if (err || spp.tt_lines < 3)
		return err ? err : -EINVAL;
	conv_init_params(&cpp);

	conv_ftls = kcalloc(nr_parts, sizeof(*conv_ftls), GFP_KERNEL);
	if (!conv_ftls)
		return -ENOMEM;

	for (i = 0; i < nr_parts; i++) {
		ssd = kzalloc(sizeof(*ssd), GFP_KERNEL);
		conv_ftls[i].ssd = ssd;
		if (!ssd) {
			err = -ENOMEM;
			goto fail;
		}
		err = ssd_init(ssd, &spp, cpu_nr_dispatcher);
		if (err)
			goto fail;
		err = conv_init_ftl(&conv_ftls[i], &cpp, ssd, i);
		if (err)
			goto fail;
	}

	/* PCIe, Write buffer are shared by all instances*/
	for (i = 1; i < nr_parts; i++) {
		kfree(conv_ftls[i].ssd->pcie->perf_model);
		kfree(conv_ftls[i].ssd->pcie);
		kfree(conv_ftls[i].ssd->write_buffer);

		conv_ftls[i].ssd->pcie = conv_ftls[0].ssd->pcie;
		conv_ftls[i].ssd->write_buffer = conv_ftls[0].ssd->write_buffer;
	}

	ns->id = id;
	ns->csi = NVME_CSI_NVM;
	ns->nr_parts = nr_parts;
	ns->ftls = (void *)conv_ftls;
	ns->size = (uint64_t)((size * 100) / cpp.pba_pcent);
	ns->mapped = mapped_addr;
	NVMEV_INFO("FTL physical space: %lld, logical space: %lld (physical/logical * 100 = %d)\n",
		   size, ns->size, cpp.pba_pcent);

	/* Match the whole-LBA capacity advertised by Identify Namespace. */
	logical_capacity = LBA_TO_BYTE(BYTE_TO_LBA(ns->size));
	NVMEV_INFO("ns %u: Logical capacity excluding OP (bytes,GiB,MiB)=%llu,%llu,%llu\n",
		   ns->id, logical_capacity, BYTE_TO_GB(logical_capacity),
		   BYTE_TO_MB(logical_capacity));
	NVMEV_INFO("ns %u: FTL partitions=%u pages/partition=%lu page-size(bytes)=%d\n",
		   ns->id, ns->nr_parts, spp.tt_pgs, spp.pgsz);
	NVMEV_INFO("ns %u: NAND geometry per partition: channels=%d luns/channel=%d "
		   "planes/lun=%d blocks/plane=%d pages/block=%d\n",
		   ns->id, spp.nchs, spp.luns_per_ch, spp.pls_per_lun, spp.blks_per_pl,
		   spp.pgs_per_blk);
	NVMEV_INFO("ns %u: Write buffer shared by all FTL partitions (bytes,KiB)=%zu,%zu\n",
		   ns->id, conv_ftls[0].ssd->write_buffer->size,
		   BYTE_TO_KB(conv_ftls[0].ssd->write_buffer->size));

	return 0;
fail:
	/* Sharing happens only after every partition has been initialized. */
	for (i = 0; i < nr_parts; i++) {
		conv_remove_ftl(&conv_ftls[i]);
		ssd_remove(conv_ftls[i].ssd);
		kfree(conv_ftls[i].ssd);
	}
	kfree(conv_ftls);
	return err;
}

static void conv_remove_namespace(struct nvmev_ns *ns)
{
	struct conv_ftl *conv_ftls = (struct conv_ftl *)ns->ftls;
	const uint32_t nr_parts = SSD_PARTITIONS;
	uint32_t i;

	/* PCIe, Write buffer are shared by all instances*/
	for (i = 1; i < nr_parts; i++) {
		/*
		 * These were freed from conv_init_namespace() already.
		 * Mark these NULL so that ssd_remove() skips it.
		 */
		conv_ftls[i].ssd->pcie = NULL;
		conv_ftls[i].ssd->write_buffer = NULL;
	}

	for (i = 0; i < nr_parts; i++) {
		conv_remove_ftl(&conv_ftls[i]);
		ssd_remove(conv_ftls[i].ssd);
		kfree(conv_ftls[i].ssd);
	}

	kfree(conv_ftls);
	ns->ftls = NULL;
}

static inline bool valid_ppa(struct conv_ftl *conv_ftl, struct ppa *ppa)
{
	struct ssdparams *spp = &conv_ftl->ssd->sp;
	int ch = ppa->g.ch;
	int lun = ppa->g.lun;
	int pl = ppa->g.pl;
	int blk = ppa->g.blk;
	int pg = ppa->g.pg;

	if (ch < 0 || ch >= spp->nchs)
		return false;
	if (lun < 0 || lun >= spp->luns_per_ch)
		return false;
	if (pl < 0 || pl >= spp->pls_per_lun)
		return false;
	if (blk < 0 || blk >= spp->blks_per_pl)
		return false;
	if (pg < 0 || pg >= spp->pgs_per_blk)
		return false;

	return true;
}

static inline bool valid_lpn(struct conv_ftl *conv_ftl, uint64_t lpn)
{
	return (lpn < conv_ftl->ssd->sp.tt_pgs);
}

static inline bool mapped_ppa(struct ppa *ppa)
{
	return !(ppa->ppa == UNMAPPED_PPA);
}

static inline struct line *get_line(struct conv_ftl *conv_ftl, struct ppa *ppa)
{
	return &(conv_ftl->lm.lines[ppa->g.blk]);
}

/* Update one page from PG_VALID to PG_INVALID. */
static void mark_page_invalid(struct conv_ftl *conv_ftl, struct ppa *ppa)
{
	struct ssdparams *spp = &conv_ftl->ssd->sp;
	struct line_mgmt *lm = &conv_ftl->lm;
	struct nand_block *blk = NULL;
	struct nand_page *pg = NULL;
	bool was_full_line = false;
	struct line *line;

	/* update corresponding page status */
	pg = get_pg(conv_ftl->ssd, ppa);
	NVMEV_ASSERT(pg->status == PG_VALID);
	pg->status = PG_INVALID;

	/* update corresponding block status */
	blk = get_blk(conv_ftl->ssd, ppa);
	NVMEV_ASSERT(blk->ipc >= 0 && blk->ipc < spp->pgs_per_blk);
	blk->ipc++;
	NVMEV_ASSERT(blk->vpc > 0 && blk->vpc <= spp->pgs_per_blk);
	blk->vpc--;

	/* update corresponding line status */
	line = get_line(conv_ftl, ppa);
	NVMEV_ASSERT(line->ipc >= 0 && line->ipc < spp->pgs_per_line);
	if (line->vpc == spp->pgs_per_line) {
		NVMEV_ASSERT(line->ipc == 0);
		was_full_line = true;
	}
	line->ipc++;
	NVMEV_ASSERT(line->vpc > 0 && line->vpc <= spp->pgs_per_line);
	/* Adjust the position of the victime line in the pq under over-writes */
	if (line->pos) {
		/* Note that line->vpc will be updated by this call */
		pqueue_change_priority(lm->victim_line_pq, line->vpc - 1, line);
	} else {
		line->vpc--;
	}

	if (was_full_line) {
		/* move line: "full" -> "victim" */
		list_del_init(&line->entry);
		lm->full_line_cnt--;
		pqueue_insert(lm->victim_line_pq, line);
		lm->victim_line_cnt++;
	}
}

static void mark_page_valid(struct conv_ftl *conv_ftl, struct ppa *ppa)
{
	struct ssdparams *spp = &conv_ftl->ssd->sp;
	struct nand_block *blk = NULL;
	struct nand_page *pg = NULL;
	struct line *line;

	/* update page status */
	pg = get_pg(conv_ftl->ssd, ppa);
	NVMEV_ASSERT(pg->status == PG_FREE);
	pg->status = PG_VALID;

	/* update corresponding block status */
	blk = get_blk(conv_ftl->ssd, ppa);
	NVMEV_ASSERT(blk->vpc >= 0 && blk->vpc < spp->pgs_per_blk);
	blk->vpc++;

	/* update corresponding line status */
	line = get_line(conv_ftl, ppa);
	NVMEV_ASSERT(line->vpc >= 0 && line->vpc < spp->pgs_per_line);
	line->vpc++;
}

static void mark_block_free(struct conv_ftl *conv_ftl, struct ppa *ppa)
{
	struct ssdparams *spp = &conv_ftl->ssd->sp;
	struct nand_block *blk = get_blk(conv_ftl->ssd, ppa);
	struct nand_page *pg = NULL;
	int i;

	for (i = 0; i < spp->pgs_per_blk; i++) {
		/* reset page status */
		pg = &blk->pg[i];
		NVMEV_ASSERT(pg->nsecs == spp->secs_per_pg);
		pg->status = PG_FREE;
	}

	/* reset block status */
	NVMEV_ASSERT(blk->npgs == spp->pgs_per_blk);
	blk->ipc = 0;
	blk->vpc = 0;
	blk->erase_cnt++;
}

/* move valid page data (already in DRAM) from victim line to a new page */
static void gc_write_page(struct conv_ftl *conv_ftl, struct ppa *old_ppa, uint64_t read_done,
			  struct gc_stats *stats)
{
	struct ssdparams *spp = &conv_ftl->ssd->sp;
	struct convparams *cpp = &conv_ftl->cp;
	struct ppa new_ppa;
	uint64_t lpn = get_rmap_ent(conv_ftl, old_ppa);

	NVMEV_ASSERT(valid_lpn(conv_ftl, lpn));
	new_ppa = get_new_page(conv_ftl, GC_IO);
	/* update maptbl */
	set_maptbl_ent(conv_ftl, lpn, &new_ppa);
	/* update rmap */
	set_rmap_ent(conv_ftl, lpn, &new_ppa);

	mark_page_valid(conv_ftl, &new_ppa);
	stats->valid_pages++;

	/* need to advance the write pointer here */
	advance_write_pointer(conv_ftl, GC_IO);

	if (cpp->enable_gc_delay) {
		struct nand_cmd gcw = {
			.type = GC_IO,
			.cmd = NAND_NOP,
			.stime = read_done,
			.interleave_pci_dma = false,
			.ppa = &new_ppa,
		};
		if (last_pg_in_wordline(conv_ftl, &new_ppa)) {
			gcw.cmd = NAND_WRITE;
			gcw.xfer_size = spp->pgsz * spp->pgs_per_oneshotpg;
		}

		gc_advance_nand(conv_ftl, &gcw, stats);
	}

}

static struct line *select_victim_line(struct conv_ftl *conv_ftl)
{
	struct line_mgmt *lm = &conv_ftl->lm;
	struct line *victim_line = NULL;

	victim_line = pqueue_peek(lm->victim_line_pq);
	if (!victim_line) {
		return NULL;
	}

	pqueue_pop(lm->victim_line_pq);
	victim_line->pos = 0;
	lm->victim_line_cnt--;

	/* victim_line is a danggling node now */
	return victim_line;
}

/* here ppa identifies the block we want to clean */
static void clean_one_flashpg(struct conv_ftl *conv_ftl, struct ppa *ppa,
			      struct gc_stats *stats)
{
	struct ssdparams *spp = &conv_ftl->ssd->sp;
	struct convparams *cpp = &conv_ftl->cp;
	struct nand_page *pg_iter = NULL;
	int cnt = 0, i = 0;
	uint64_t completed_time = 0;
	struct ppa ppa_copy = *ppa;

	for (i = 0; i < spp->pgs_per_flashpg; i++) {
		pg_iter = get_pg(conv_ftl->ssd, &ppa_copy);
		/* there shouldn't be any free page in victim blocks */
		NVMEV_ASSERT(pg_iter->status != PG_FREE);
		if (pg_iter->status == PG_VALID)
			cnt++;

		ppa_copy.g.pg++;
	}

	ppa_copy = *ppa;

	if (cnt <= 0)
		return;

	if (cpp->enable_gc_delay) {
		struct nand_cmd gcr = {
			.type = GC_IO,
			.cmd = NAND_READ,
			.stime = 0,
			.xfer_size = spp->pgsz * cnt,
			.interleave_pci_dma = false,
			.ppa = &ppa_copy,
		};
		completed_time = gc_advance_nand(conv_ftl, &gcr, stats);
	}

	for (i = 0; i < spp->pgs_per_flashpg; i++) {
		pg_iter = get_pg(conv_ftl->ssd, &ppa_copy);

		/* there shouldn't be any free page in victim blocks */
		if (pg_iter->status == PG_VALID) {
			/* delay the maptbl update until "write" happens */
			gc_write_page(conv_ftl, &ppa_copy, completed_time, stats);
		}

		ppa_copy.g.pg++;
	}
}

static void mark_line_free(struct conv_ftl *conv_ftl, struct ppa *ppa)
{
	struct line_mgmt *lm = &conv_ftl->lm;
	struct line *line = get_line(conv_ftl, ppa);
	line->ipc = 0;
	line->vpc = 0;
	/* move this line to free line list */
	list_add_tail(&line->entry, &lm->free_line_list);
	lm->free_line_cnt++;
}

static int do_gc(struct conv_ftl *conv_ftl, struct nvmev_latency_sample *latency)
{
	struct line *victim_line = NULL;
	struct ssdparams *spp = &conv_ftl->ssd->sp;
	struct ppa ppa = { .ppa = 0 };
	struct nvmev_gc_event event;
	struct gc_stats stats = {
		.start_ns = cpu_clock(conv_ftl->ssd->cpu_nr_dispatcher),
		.latency = latency,
	};
	int flashpg;

	victim_line = select_victim_line(conv_ftl);
	if (!victim_line) {
		return -1;
	}

	ppa.g.blk = victim_line->id;
	nvmev_gc_begin(&event, conv_ftl->partition_id, GC_DATA, stats.start_ns);
	event.victims = 1;
	event.victim_ids[0] = victim_line->id;
	event.valid_bytes = (u64)victim_line->vpc * spp->pgsz;
	event.net_bytes = (u64)victim_line->ipc * spp->pgsz;
	stats.start_ppa = ppa;
	stats.end_ns = stats.start_ns;
	conv_ftl->gc_count++;
	NVMEV_DEBUG_VERBOSE("GC-ing line:%d,ipc=%d(%d),victim=%d,full=%d,free=%d\n", ppa.g.blk,
		    victim_line->ipc, victim_line->vpc, conv_ftl->lm.victim_line_cnt,
		    conv_ftl->lm.full_line_cnt, conv_ftl->lm.free_line_cnt);

	conv_ftl->wfc.credits_to_refill = victim_line->ipc;

	/* copy back valid data */
	for (flashpg = 0; flashpg < spp->flashpgs_per_blk; flashpg++) {
		int ch, lun;

		ppa.g.pg = flashpg * spp->pgs_per_flashpg;
		for (ch = 0; ch < spp->nchs; ch++) {
			for (lun = 0; lun < spp->luns_per_ch; lun++) {
				ppa.g.ch = ch;
				ppa.g.lun = lun;
				ppa.g.pl = 0;
				clean_one_flashpg(conv_ftl, &ppa, &stats);

				if (flashpg == (spp->flashpgs_per_blk - 1)) {
					struct convparams *cpp = &conv_ftl->cp;

					mark_block_free(conv_ftl, &ppa);

					if (cpp->enable_gc_delay) {
						struct nand_cmd gce = {
							.type = GC_IO,
							.cmd = NAND_ERASE,
							.stime = 0,
							.interleave_pci_dma = false,
							.ppa = &ppa,
						};
						gc_advance_nand(conv_ftl, &gce, &stats);
					}

				}
			}
		}
	}

	/* update line status */
	mark_line_free(conv_ftl, &ppa);
	/* Cover metadata work and every scheduled GC completion; exclude log I/O. */
	stats.end_ns = max(stats.end_ns, cpu_clock(conv_ftl->ssd->cpu_nr_dispatcher));
	event.data_bytes = stats.valid_pages * spp->pgsz;
	event.lines = 1;
	nvmev_gc_end(&event, 0, stats.end_ns, -1);
	record_gc(conv_ftl, &stats);

	return 0;
}

static void foreground_gc(struct conv_ftl *conv_ftl, struct nvmev_latency_sample *latency)
{
	if (should_gc_high(conv_ftl)) {
		NVMEV_DEBUG_VERBOSE("should_gc_high passed");
		/* perform GC here until !should_gc(conv_ftl) */
		do_gc(conv_ftl, latency);
	}
}

static bool is_same_flash_page(struct conv_ftl *conv_ftl, struct ppa ppa1, struct ppa ppa2)
{
	struct ssdparams *spp = &conv_ftl->ssd->sp;
	uint32_t ppa1_page = ppa1.g.pg / spp->pgs_per_flashpg;
	uint32_t ppa2_page = ppa2.g.pg / spp->pgs_per_flashpg;

	return (ppa1.h.blk_in_ssd == ppa2.h.blk_in_ssd) && (ppa1_page == ppa2_page);
}

static bool conv_pending_ppa(struct conv_ftl *ftl, struct ppa p)
{
	u32 pages = ftl->ssd->sp.pgs_per_oneshotpg;

	p.g.pg -= p.g.pg % pages;
	return ftl->pending.pages && ftl->pending.first.ppa == p.ppa;
}

static u64 conv_program_pending(struct conv_ftl *ftl, struct nvmev_request *req,
			       struct nvmev_result *ret, u64 start)
{
	struct conv_pending_write *pending = &ftl->pending;
	struct ssdparams *sp = &ftl->ssd->sp;
	u32 padding = sp->pgs_per_oneshotpg - pending->pages;
	struct nand_cmd program = {
		.type = USER_IO,
		.cmd = NAND_WRITE,
		.xfer_size = sp->pgsz * sp->pgs_per_oneshotpg,
		.stime = max(start, pending->ready),
		.ppa = &pending->first,
		.latency = &ret->latency,
	};
	u64 done;
	u32 i;

	if (!pending->pages)
		return start;
	for (i = 0; i < padding; i++) {
		struct ppa pad = get_new_page(ftl, USER_IO);
		struct nand_page *pg = get_pg(ftl->ssd, &pad);

		NVMEV_ASSERT(pg->status == PG_FREE);
		pg->status = PG_INVALID;
		get_blk(ftl->ssd, &pad)->ipc++;
		get_line(ftl, &pad)->ipc++;
		advance_write_pointer(ftl, USER_IO);
	}
	/* Defer the normal GC credit check to the write path. */
	ftl->wfc.write_credits -= padding;
	ftl->ssd->data_padding_bytes += (u64)padding * sp->pgsz;
	done = ssd_advance_nand(ftl->ssd, &program);
	ssd_record_buffered_program(ftl->ssd, pending->first, pending->ready, done);
	schedule_internal_operation(req->sq_id, done, ftl->ssd->write_buffer,
				    pending->pages * sp->pgsz);
	pending->pages = 0;
	pending->ready = 0;
	return done;
}

static bool conv_read(struct nvmev_ns *ns, struct nvmev_request *req, struct nvmev_result *ret)
{
	struct conv_ftl *conv_ftls = (struct conv_ftl *)ns->ftls;
	struct conv_ftl *conv_ftl = &conv_ftls[0];
	/* spp are shared by all instances*/
	struct ssdparams *spp = &conv_ftl->ssd->sp;

	struct nvme_command *cmd = req->cmd;
	uint64_t lba = le64_to_cpu(cmd->rw.slba);
	uint64_t nr_lba = (uint64_t)le16_to_cpu(cmd->rw.length) + 1;
	uint64_t start_lpn = lba / spp->secs_per_pg;
	uint64_t end_lpn = (lba + nr_lba - 1) / spp->secs_per_pg;
	uint64_t lpn;
	uint64_t nsecs_start = req->nsecs_start;
	uint64_t nsecs_completed, nsecs_latest = nsecs_start;
	uint32_t xfer_size, i;
	uint32_t nr_parts = ns->nr_parts;

	struct ppa prev_ppa;
	struct nand_cmd srd = {
		.type = USER_IO,
		.cmd = NAND_READ,
		.stime = nsecs_start,
		.interleave_pci_dma = true,
		.latency = &ret->latency,
	};

	NVMEV_ASSERT(conv_ftls);
	NVMEV_DEBUG_VERBOSE("%s: start_lpn=%lld, len=%lld, end_lpn=%lld", __func__, start_lpn, nr_lba, end_lpn);
	if ((end_lpn / nr_parts) >= spp->tt_pgs) {
		NVMEV_ERROR("%s: lpn passed FTL range (start_lpn=%lld > tt_pgs=%ld)\n", __func__,
			    start_lpn, spp->tt_pgs);
		ret->status = NVME_SC_LBA_RANGE;
		return true;
	}

	ret->read_hits.read_lpns = end_lpn - start_lpn + 1;
	ret->read_hits.dram_hits = ret->read_hits.read_lpns;
	if (LBA_TO_BYTE(nr_lba) <= (KB(4) * nr_parts)) {
		srd.stime += spp->fw_4kb_rd_lat;
	} else {
		srd.stime += spp->fw_rd_lat;
	}
	nvmev_latency_span(&ret->latency, LAT_FIRMWARE, nsecs_start, srd.stime);

	/* Unwritten pages still incur firmware latency. */
	nsecs_latest = srd.stime;
	for (i = 0; (i < nr_parts) && (start_lpn <= end_lpn); i++, start_lpn++) {
		conv_ftl = &conv_ftls[start_lpn % nr_parts];
		xfer_size = 0;
		prev_ppa.ppa = UNMAPPED_PPA;

		/* normal IO read path */
		for (lpn = start_lpn; lpn <= end_lpn; lpn += nr_parts) {
			uint64_t local_lpn;
			u64 forward;
			bool pending;
			struct ppa cur_ppa;

			local_lpn = lpn / nr_parts;
			cur_ppa = get_maptbl_ent(conv_ftl, local_lpn);
			if (!mapped_ppa(&cur_ppa) || !valid_ppa(conv_ftl, &cur_ppa)) {
				NVMEV_DEBUG_VERBOSE("lpn 0x%llx not mapped to valid ppa\n", local_lpn);
				NVMEV_DEBUG_VERBOSE("Invalid ppa,ch:%d,lun:%d,blk:%d,pl:%d,pg:%d\n",
					    cur_ppa.g.ch, cur_ppa.g.lun, cur_ppa.g.blk,
					    cur_ppa.g.pl, cur_ppa.g.pg);
				continue;
			}

			pending = conv_pending_ppa(conv_ftl, cur_ppa);
			forward = ssd_buffer_read_start(conv_ftl->ssd, cur_ppa, srd.stime,
							pending ? conv_ftl->pending.ready : 0);
			// aggregate read io in same flash page
			if (!forward && !pending && xfer_size &&
			    is_same_flash_page(conv_ftl, cur_ppa, prev_ppa)) {
				xfer_size += spp->pgsz;
				continue;
			}

			if (xfer_size > 0) {
				srd.xfer_size = xfer_size;
				srd.ppa = &prev_ppa;
				nsecs_completed = ssd_advance_nand(conv_ftl->ssd, &srd);
				nsecs_latest = max(nsecs_completed, nsecs_latest);
			}

			if (forward) {
				nsecs_completed = ssd_advance_buffer_read(conv_ftl->ssd, forward,
									  &ret->latency);
				nsecs_latest = max(nsecs_completed, nsecs_latest);
				xfer_size = 0;
				continue;
			}
			if (pending)
				conv_program_pending(conv_ftl, req, ret, srd.stime);
			/* The NAND read shares the program's LUN and waits for it. */
			xfer_size = spp->pgsz;
			prev_ppa = cur_ppa;
		}

		// issue remaining io
		if (xfer_size > 0) {
			srd.xfer_size = xfer_size;
			srd.ppa = &prev_ppa;
			nsecs_completed = ssd_advance_nand(conv_ftl->ssd, &srd);
			nsecs_latest = max(nsecs_completed, nsecs_latest);
		}
	}

	ret->nsecs_target = nsecs_latest;
	ret->status = NVME_SC_SUCCESS;
	return true;
}

static bool conv_write(struct nvmev_ns *ns, struct nvmev_request *req, struct nvmev_result *ret)
{
	struct conv_ftl *conv_ftls = (struct conv_ftl *)ns->ftls;
	struct conv_ftl *conv_ftl = &conv_ftls[0];

	/* wbuf and spp are shared by all instances */
	struct ssdparams *spp = &conv_ftl->ssd->sp;
	struct buffer *wbuf = conv_ftl->ssd->write_buffer;

	struct nvme_command *cmd = req->cmd;
	uint64_t lba = le64_to_cpu(cmd->rw.slba);
	uint64_t nr_lba = (uint64_t)le16_to_cpu(cmd->rw.length) + 1;
	uint64_t start_lpn = lba / spp->secs_per_pg;
	uint64_t end_lpn = (lba + nr_lba - 1) / spp->secs_per_pg;

	uint64_t lpn;
	uint32_t nr_parts = ns->nr_parts;

	uint64_t nsecs_latest;
	uint64_t nsecs_xfer_completed;
	uint32_t allocated_buf_size;
	uint32_t buffer_bytes = (end_lpn - start_lpn + 1) * spp->pgsz;

	NVMEV_DEBUG_VERBOSE("%s: start_lpn=%lld, len=%lld, end_lpn=%lld", __func__, start_lpn, nr_lba, end_lpn);
	if ((end_lpn / nr_parts) >= spp->tt_pgs) {
		NVMEV_ERROR("%s: lpn passed FTL range (start_lpn=%lld > tt_pgs=%ld)\n",
				__func__, start_lpn, spp->tt_pgs);
		ret->status = NVME_SC_LBA_RANGE;
		return true;
	}

	/* Each touched mapping page consumes 4 KiB, including partial-page writes. */
	allocated_buf_size = buffer_allocate(wbuf, buffer_bytes);
	if (allocated_buf_size < buffer_bytes)
		return false;

	nsecs_latest =
		ssd_advance_write_buffer(conv_ftl->ssd, req->nsecs_start, LBA_TO_BYTE(nr_lba),
					 &ret->latency);
	nsecs_xfer_completed = nsecs_latest;

	for (lpn = start_lpn; lpn <= end_lpn; lpn++) {
		uint64_t local_lpn;
		struct ppa ppa;

		conv_ftl = &conv_ftls[lpn % nr_parts];
		local_lpn = lpn / nr_parts;
		ppa = get_maptbl_ent(
			conv_ftl, local_lpn); // Check whether the given LPN has been written before
		if (mapped_ppa(&ppa)) {
			/* update old page information first */
			mark_page_invalid(conv_ftl, &ppa);
			set_rmap_ent(conv_ftl, INVALID_LPN, &ppa);
			NVMEV_DEBUG("%s: %lld is invalid, ", __func__, ppa2pgidx(conv_ftl, &ppa));
		}

		/* new write */
		ppa = get_new_page(conv_ftl, USER_IO);
		/* update maptbl */
		set_maptbl_ent(conv_ftl, local_lpn, &ppa);
		NVMEV_DEBUG("%s: got new ppa %lld, ", __func__, ppa2pgidx(conv_ftl, &ppa));
		/* update rmap */
		set_rmap_ent(conv_ftl, local_lpn, &ppa);

		mark_page_valid(conv_ftl, &ppa);
		if (!conv_ftl->pending.pages)
			conv_ftl->pending.first = ppa;
		conv_ftl->pending.pages++;
		conv_ftl->pending.ready = max(conv_ftl->pending.ready, nsecs_xfer_completed);

		/* need to advance the write pointer here */
		advance_write_pointer(conv_ftl, USER_IO);

		/* Aggregate write io in flash page */
		if (last_pg_in_wordline(conv_ftl, &ppa)) {
			u64 done = conv_program_pending(conv_ftl, req, ret, nsecs_xfer_completed);

			nsecs_latest = max(nsecs_latest, done);
		}

		consume_write_credit(conv_ftl);
		check_and_refill_write_credit(conv_ftl, &ret->latency);
	}

	if ((le16_to_cpu(cmd->rw.control) & NVME_RW_FUA) || (spp->write_early_completion == 0)) {
		for (lpn = start_lpn; lpn <= end_lpn && lpn - start_lpn < nr_parts; lpn++) {
			u64 done = conv_program_pending(&conv_ftls[lpn % nr_parts], req, ret,
							nsecs_xfer_completed);

			nsecs_latest = max(nsecs_latest, done);
		}
		/* Wait all flash operations */
		ret->nsecs_target = nsecs_latest;
	} else {
		/* Early completion */
		ret->nsecs_target = nsecs_xfer_completed;
	}
	ret->status = NVME_SC_SUCCESS;

	return true;
}

static void conv_flush(struct nvmev_ns *ns, struct nvmev_request *req, struct nvmev_result *ret)
{
	uint64_t start, latest;
	uint32_t i;
	struct conv_ftl *conv_ftls = (struct conv_ftl *)ns->ftls;

	start = req->nsecs_start;
	latest = start;
	for (i = 0; i < ns->nr_parts; i++) {
		u64 done = conv_program_pending(&conv_ftls[i], req, ret, start);

		latest = max(latest, done);
		latest = max(latest, ssd_next_idle_time(conv_ftls[i].ssd));
	}

	NVMEV_DEBUG_VERBOSE("%s: latency=%llu\n", __func__, latest - start);

	ret->status = NVME_SC_SUCCESS;
	ret->nsecs_target = latest;
	nvmev_latency_span(&ret->latency, LAT_FLUSH_WAIT, start, latest);
	return;
}

static bool conv_proc_nvme_io_cmd(struct nvmev_ns *ns, struct nvmev_request *req, struct nvmev_result *ret)
{
	struct nvme_command *cmd = req->cmd;

	NVMEV_ASSERT(ns->csi == NVME_CSI_NVM);

	if (cmd->common.opcode == nvme_cmd_read || cmd->common.opcode == nvme_cmd_write) {
		uint64_t slba = le64_to_cpu(cmd->rw.slba);
		uint64_t nlb = (uint64_t)le16_to_cpu(cmd->rw.length) + 1;
		uint64_t capacity = BYTE_TO_LBA(ns->size);

		/* Subtraction avoids overflowing slba + nlb on malformed commands. */
		if (slba >= capacity || nlb > capacity - slba) {
			ret->status = NVME_SC_LBA_RANGE;
			return true;
		}
		if (LBA_TO_BYTE(nlb) > (PAGE_SIZE << MDTS)) {
			ret->status = NVME_SC_INVALID_FIELD;
			return true;
		}
	}

	switch (cmd->common.opcode) {
	case nvme_cmd_write:
		if (!conv_write(ns, req, ret))
			return false;
		break;
	case nvme_cmd_read:
		if (!conv_read(ns, req, ret))
			return false;
		break;
	case nvme_cmd_flush:
		conv_flush(ns, req, ret);
		break;
	default:
		ret->status = NVME_SC_INVALID_OPCODE;
		NVMEV_ERROR("%s: command not implemented: %s (0x%x)\n", __func__,
				nvme_opcode_string(cmd->common.opcode), cmd->common.opcode);
		break;
	}

	return true;
}

const struct nvmev_ftl_ops nvmev_conv_ops = {
	.name = "conv",
	.init_namespace = conv_init_namespace,
	.remove_namespace = conv_remove_namespace,
	.proc_io_cmd = conv_proc_nvme_io_cmd,
	/* Same conservative bound as the original dispatcher, excluding host/sentinel. */
	.max_internal_ops = 2 * SSD_PARTITIONS +
		DIV_ROUND_UP((PAGE_SIZE << MDTS) + KB(4), ONESHOT_PAGE_SIZE),
};
