// SPDX-License-Identifier: GPL-2.0-only

#include <linux/atomic.h>
#include <linux/ktime.h>
#include <linux/moduleparam.h>
#include <linux/sched/clock.h>
#include <linux/vmalloc.h>

#include "nvmev.h"
#include "ssd.h"

#define NVMEV_LOG_IMPLEMENTATION
#include "nvmev_log.h"

/* Fixed absolute path: kernel threads do not use the project's working directory. */
#define FLASH_WRITE_LOG_PATH "/home/miriel/myFiles/nvmevirt/result/writelog.txt"
#define FLASH_WRITE_LOG_INTERVAL 10000ULL

/* Module-wide totals include USER_IO and GC_IO across every FTL partition. */
static atomic64_t flash_write_cnt = ATOMIC64_INIT(0);
static DEFINE_MUTEX(flash_write_log_lock);
static bool flash_write_log_initialized;
static bool read_from_write_buffer = true;
module_param(read_from_write_buffer, bool, 0444);
MODULE_PARM_DESC(read_from_write_buffer, "Forward reads of buffered host data before NAND program completes");

struct ssd_buffered_program {
	u64 data_ready, done;
};

static void ssd_record_flash_write(void)
{
	uint64_t cnt = atomic64_inc_return(&flash_write_cnt);
	int ret;

	if (cnt != 1 && cnt % FLASH_WRITE_LOG_INTERVAL != 0)
		return;

	/* The dispatcher serializes NAND commands; protect first-log state as well. */
	mutex_lock(&flash_write_log_lock);
	if (flash_write_log_initialized)
		ret = NVMEV_LOG_FILE(FLASH_WRITE_LOG_PATH, "write test %llu", cnt);
	else
		ret = NVMEV_LOG_FILE_RESET(FLASH_WRITE_LOG_PATH, "write test %llu", cnt);

	/* Retry reset at the next threshold if initialization failed. */
	if (!ret)
		flash_write_log_initialized = true;
	mutex_unlock(&flash_write_log_lock);

	if (ret)
		NVMEV_ERROR("Failed to log flash write %llu to %s: %d\n",
			    cnt, FLASH_WRITE_LOG_PATH, ret);
}

static inline uint64_t __get_ioclock(struct ssd *ssd)
{
	return cpu_clock(ssd->cpu_nr_dispatcher);
}

void buffer_init(struct buffer *buf, size_t size)
{
	spin_lock_init(&buf->lock);
	buf->size = size;
	buf->remaining = size;
}

uint32_t buffer_allocate(struct buffer *buf, size_t size)
{
	if (size > buf->size)
		return 0;

	while (!spin_trylock(&buf->lock)) {
		cpu_relax();
	}

	if (buf->remaining < size) {
		size = 0;
	}

	buf->remaining -= size;

	spin_unlock(&buf->lock);
	return size;
}

bool buffer_release(struct buffer *buf, size_t size)
{
	while (!spin_trylock(&buf->lock))
		;
	NVMEV_ASSERT(size <= buf->size - buf->remaining);
	buf->remaining += size;
	spin_unlock(&buf->lock);

	return true;
}

int ssd_init_params(struct ssdparams *spp, uint64_t capacity, uint32_t nparts)
{
	uint64_t blk_size, total_size;

	if (!nparts || !capacity || NAND_CHANNELS <= 0 || NAND_CHANNELS > 256 ||
	    NAND_CHANNELS % nparts || LUNS_PER_NAND_CH <= 0 ||
	    LUNS_PER_NAND_CH > 256 || PLNS_PER_LUN != 1 ||
	    FLASH_PAGE_SIZE < 4096 || ONESHOT_PAGE_SIZE < FLASH_PAGE_SIZE ||
	    FLASH_PAGE_SIZE % 4096 || ONESHOT_PAGE_SIZE % FLASH_PAGE_SIZE ||
	    LBA_SIZE > 4096 || 4096 % LBA_SIZE || CELL_MODE <= 0 ||
	    CELL_MODE > MAX_CELL_TYPES || !NAND_CHANNEL_BANDWIDTH || !PCIE_BANDWIDTH ||
	    MAX_CH_XFER_SIZE <= 0 ||
	    BLKS_PER_PLN < 0 || BLKS_PER_PLN > 65536 ||
	    (BLKS_PER_PLN == 0 && BLK_SIZE <= 0))
		return -EINVAL;
	memset(spp, 0, sizeof(*spp));

	spp->secsz = LBA_SIZE;
	spp->secs_per_pg = 4096 / LBA_SIZE; // pg == 4KB
	spp->pgsz = spp->secsz * spp->secs_per_pg;

	spp->nchs = NAND_CHANNELS;
	spp->pls_per_lun = PLNS_PER_LUN;
	spp->luns_per_ch = LUNS_PER_NAND_CH;
	spp->cell_mode = CELL_MODE;

	/* partitioning SSD by dividing channel*/
	NVMEV_ASSERT((spp->nchs % nparts) == 0);
	spp->nchs /= nparts;
	capacity /= nparts;

	if (BLKS_PER_PLN > 0) {
		/* flashpgs_per_blk depends on capacity */
		spp->blks_per_pl = BLKS_PER_PLN;
		blk_size = DIV_ROUND_UP_ULL(capacity, (u64)spp->blks_per_pl * spp->pls_per_lun *
							  spp->luns_per_ch * spp->nchs);
	} else {
		NVMEV_ASSERT(BLK_SIZE > 0);
		blk_size = BLK_SIZE;
		if (blk_size > 65536ULL * spp->pgsz)
			return -EINVAL;
		total_size = DIV_ROUND_UP_ULL(capacity, blk_size * spp->pls_per_lun *
							  spp->luns_per_ch * spp->nchs);
		if (total_size > 65536)
			return -EINVAL;
		spp->blks_per_pl = total_size;
	}

	if (!blk_size || DIV_ROUND_UP_ULL(blk_size, ONESHOT_PAGE_SIZE) >
			65536 / (ONESHOT_PAGE_SIZE / 4096) ||
	    spp->blks_per_pl <= 0 || spp->blks_per_pl > 65536)
		return -EINVAL;

	NVMEV_ASSERT((ONESHOT_PAGE_SIZE % spp->pgsz) == 0 && (FLASH_PAGE_SIZE % spp->pgsz) == 0);
	NVMEV_ASSERT((ONESHOT_PAGE_SIZE % FLASH_PAGE_SIZE) == 0);

	spp->pgs_per_oneshotpg = ONESHOT_PAGE_SIZE / (spp->pgsz);
	spp->oneshotpgs_per_blk = DIV_ROUND_UP(blk_size, ONESHOT_PAGE_SIZE);

	spp->pgs_per_flashpg = FLASH_PAGE_SIZE / (spp->pgsz);
	spp->flashpgs_per_blk = (ONESHOT_PAGE_SIZE / FLASH_PAGE_SIZE) * spp->oneshotpgs_per_blk;

	spp->pgs_per_blk = spp->pgs_per_oneshotpg * spp->oneshotpgs_per_blk;

	spp->write_unit_size = WRITE_UNIT_SIZE;

	spp->pg_4kb_rd_lat[CELL_TYPE_LSB] = NAND_4KB_READ_LATENCY_LSB;
	spp->pg_4kb_rd_lat[CELL_TYPE_MSB] = NAND_4KB_READ_LATENCY_MSB;
	spp->pg_4kb_rd_lat[CELL_TYPE_CSB] = NAND_4KB_READ_LATENCY_CSB;
	spp->pg_rd_lat[CELL_TYPE_LSB] = NAND_READ_LATENCY_LSB;
	spp->pg_rd_lat[CELL_TYPE_MSB] = NAND_READ_LATENCY_MSB;
	spp->pg_rd_lat[CELL_TYPE_CSB] = NAND_READ_LATENCY_CSB;
	spp->pg_wr_lat = NAND_PROG_LATENCY;
	spp->blk_er_lat = NAND_ERASE_LATENCY;
	spp->max_ch_xfer_size = MAX_CH_XFER_SIZE;

	spp->fw_4kb_rd_lat = FW_4KB_READ_LATENCY;
	spp->fw_rd_lat = FW_READ_LATENCY;
	spp->fw_ch_xfer_lat = FW_CH_XFER_LATENCY;
	spp->fw_wbuf_lat0 = FW_WBUF_LATENCY0;
	spp->fw_wbuf_lat1 = FW_WBUF_LATENCY1;

	spp->ch_bandwidth = NAND_CHANNEL_BANDWIDTH;
	spp->pcie_bandwidth = PCIE_BANDWIDTH;

	spp->write_buffer_size = GLOBAL_WB_SIZE;
	spp->write_early_completion = WRITE_EARLY_COMPLETION;

	/* calculated values */
	spp->secs_per_blk = spp->secs_per_pg * spp->pgs_per_blk;
	spp->secs_per_pl = spp->secs_per_blk * spp->blks_per_pl;
	spp->secs_per_lun = spp->secs_per_pl * spp->pls_per_lun;
	spp->secs_per_ch = spp->secs_per_lun * spp->luns_per_ch;
	spp->tt_secs = spp->secs_per_ch * spp->nchs;

	spp->pgs_per_pl = spp->pgs_per_blk * spp->blks_per_pl;
	spp->pgs_per_lun = spp->pgs_per_pl * spp->pls_per_lun;
	spp->pgs_per_ch = spp->pgs_per_lun * spp->luns_per_ch;
	spp->tt_pgs = spp->pgs_per_ch * spp->nchs;

	spp->blks_per_lun = spp->blks_per_pl * spp->pls_per_lun;
	spp->blks_per_ch = spp->blks_per_lun * spp->luns_per_ch;
	spp->tt_blks = spp->blks_per_ch * spp->nchs;

	spp->pls_per_ch = spp->pls_per_lun * spp->luns_per_ch;
	spp->tt_pls = spp->pls_per_ch * spp->nchs;

	spp->tt_luns = spp->luns_per_ch * spp->nchs;

	/* line is special, put it at the end */
	spp->blks_per_line = spp->tt_luns; /* TODO: to fix under multiplanes */
	spp->pgs_per_line = spp->blks_per_line * spp->pgs_per_blk;
	spp->secs_per_line = spp->pgs_per_line * spp->secs_per_pg;
	spp->tt_lines = spp->blks_per_lun;
	/* TODO: to fix under multiplanes */ // lun size is super-block(line) size

	total_size = (unsigned long)spp->tt_luns * spp->blks_per_lun * spp->pgs_per_blk *
		     spp->secsz * spp->secs_per_pg;
	blk_size = spp->pgs_per_blk * spp->secsz * spp->secs_per_pg;
	NVMEV_INFO(
		"Total Capacity(GiB,MiB)=%llu,%llu chs=%u luns=%lu lines=%lu blk-size(MiB,KiB)=%u,%u line-size(MiB,KiB)=%lu,%lu",
		BYTE_TO_GB(total_size), BYTE_TO_MB(total_size), spp->nchs, spp->tt_luns,
		spp->tt_lines, BYTE_TO_MB(spp->pgs_per_blk * spp->pgsz),
		BYTE_TO_KB(spp->pgs_per_blk * spp->pgsz), BYTE_TO_MB(spp->pgs_per_line * spp->pgsz),
		BYTE_TO_KB(spp->pgs_per_line * spp->pgsz));
	return 0;
}

static void ssd_init_nand_page(struct nand_page *pg, struct ssdparams *spp)
{
	pg->nsecs = spp->secs_per_pg;
	pg->status = PG_FREE;
}

static int ssd_init_nand_blk(struct nand_block *blk, struct ssdparams *spp)
{
	int i;
	blk->npgs = spp->pgs_per_blk;
	blk->pg = kcalloc(blk->npgs, sizeof(*blk->pg), GFP_KERNEL);
	if (!blk->pg)
		return -ENOMEM;
	for (i = 0; i < blk->npgs; i++) {
		ssd_init_nand_page(&blk->pg[i], spp);
	}
	blk->ipc = 0;
	blk->vpc = 0;
	blk->erase_cnt = 0;
	return 0;
}

static void ssd_remove_nand_blk(struct nand_block *blk)
{
	kfree(blk->pg);
}

static int ssd_init_nand_plane(struct nand_plane *pl, struct ssdparams *spp)
{
	int i;
	pl->nblks = spp->blks_per_pl;
	pl->blk = kcalloc(pl->nblks, sizeof(*pl->blk), GFP_KERNEL);
	if (!pl->blk)
		return -ENOMEM;
	for (i = 0; i < pl->nblks; i++) {
		if (ssd_init_nand_blk(&pl->blk[i], spp))
			return -ENOMEM;
	}
	return 0;
}

static void ssd_remove_nand_plane(struct nand_plane *pl)
{
	int i;

	for (i = 0; pl->blk && i < pl->nblks; i++)
		ssd_remove_nand_blk(&pl->blk[i]);

	kfree(pl->blk);
}

static int ssd_init_nand_lun(struct nand_lun *lun, struct ssdparams *spp)
{
	int i;
	lun->npls = spp->pls_per_lun;
	lun->pl = kcalloc(lun->npls, sizeof(*lun->pl), GFP_KERNEL);
	if (!lun->pl)
		return -ENOMEM;
	for (i = 0; i < lun->npls; i++) {
		if (ssd_init_nand_plane(&lun->pl[i], spp))
			return -ENOMEM;
	}
	lun->next_lun_avail_time = 0;
	return 0;
}

static void ssd_remove_nand_lun(struct nand_lun *lun)
{
	int i;

	for (i = 0; lun->pl && i < lun->npls; i++)
		ssd_remove_nand_plane(&lun->pl[i]);

	kfree(lun->pl);
}

static int ssd_init_ch(struct ssd_channel *ch, struct ssdparams *spp)
{
	int i;
	ch->nluns = spp->luns_per_ch;
	ch->lun = kcalloc(ch->nluns, sizeof(*ch->lun), GFP_KERNEL);
	if (!ch->lun)
		return -ENOMEM;
	for (i = 0; i < ch->nluns; i++) {
		if (ssd_init_nand_lun(&ch->lun[i], spp))
			return -ENOMEM;
	}

	ch->perf_model = kmalloc(sizeof(struct channel_model), GFP_KERNEL);
	if (!ch->perf_model)
		return -ENOMEM;
	chmodel_init(ch->perf_model, spp->ch_bandwidth);

	/* Add firmware overhead */
	ch->perf_model->xfer_lat += (spp->fw_ch_xfer_lat * UNIT_XFER_SIZE / KB(4));
	return 0;
}

static void ssd_remove_ch(struct ssd_channel *ch)
{
	int i;

	kfree(ch->perf_model);

	for (i = 0; ch->lun && i < ch->nluns; i++)
		ssd_remove_nand_lun(&ch->lun[i]);

	kfree(ch->lun);
}

static int ssd_init_pcie(struct ssd_pcie *pcie, struct ssdparams *spp)
{
	pcie->perf_model = kmalloc(sizeof(struct channel_model), GFP_KERNEL);
	if (!pcie->perf_model)
		return -ENOMEM;
	chmodel_init(pcie->perf_model, spp->pcie_bandwidth);
	return 0;
}

int ssd_init(struct ssd *ssd, struct ssdparams *spp, uint32_t cpu_nr_dispatcher)
{
	u32 i;

	memset(ssd, 0, sizeof(*ssd));
	ssd->sp = *spp;
	ssd->cpu_nr_dispatcher = cpu_nr_dispatcher;
	ssd->ch = kcalloc(spp->nchs, sizeof(*ssd->ch), GFP_KERNEL);
	if (!ssd->ch)
		goto nomem;
	for (i = 0; i < spp->nchs; i++)
		if (ssd_init_ch(&ssd->ch[i], spp))
			goto nomem;
	ssd->pcie = kzalloc(sizeof(*ssd->pcie), GFP_KERNEL);
	if (!ssd->pcie || ssd_init_pcie(ssd->pcie, spp))
		goto nomem;
	ssd->write_buffer = kmalloc(sizeof(*ssd->write_buffer), GFP_KERNEL);
	if (!ssd->write_buffer)
		goto nomem;
	buffer_init(ssd->write_buffer, spp->write_buffer_size);
	if (read_from_write_buffer) {
		ssd->buffered_programs = kvcalloc(spp->tt_pgs / spp->pgs_per_oneshotpg,
						sizeof(*ssd->buffered_programs), GFP_KERNEL);
		if (!ssd->buffered_programs)
			goto nomem;
	}
	return 0;
nomem:
	ssd_remove(ssd);
	return -ENOMEM;
}

void ssd_remove(struct ssd *ssd)
{
	u32 i;

	if (!ssd)
		return;
	if (ssd->buffer_read_pages || ssd->data_read_commands || ssd->metadata_read_commands ||
	    ssd->gc_read_commands || ssd->data_padding_bytes)
		NVMEV_INFO("data I/O: buffer_read_pages=%llu data_nand_reads=%llu metadata_oob_reads=%llu gc_nand_reads=%llu data_padding_bytes=%llu\n",
			   ssd->buffer_read_pages, ssd->data_read_commands, ssd->metadata_read_commands,
			   ssd->gc_read_commands, ssd->data_padding_bytes);
	kvfree(ssd->buffered_programs);
	ssd->buffered_programs = NULL;
	kfree(ssd->write_buffer);
	if (ssd->pcie) {
		kfree(ssd->pcie->perf_model);
		kfree(ssd->pcie);
	}
	for (i = 0; ssd->ch && i < ssd->sp.nchs; i++)
		ssd_remove_ch(&ssd->ch[i]);
	kfree(ssd->ch);
	ssd->ch = NULL;
	ssd->pcie = NULL;
	ssd->write_buffer = NULL;
}

uint64_t ssd_advance_pcie(struct ssd *ssd, uint64_t request_time, uint64_t length,
			struct nvmev_latency_sample *latency)
{
	struct channel_model *perf_model = ssd->pcie->perf_model;
	uint64_t completed = chmodel_request(perf_model, request_time, length);

	nvmev_latency_span(latency, LAT_PCIE, request_time, completed);
	return completed;
}

static struct ssd_buffered_program *ssd_buffered_unit(struct ssd *ssd, struct ppa p)
{
	const struct ssdparams *sp = &ssd->sp;
	u64 page = p.g.ch * sp->pgs_per_ch + p.g.lun * sp->pgs_per_lun +
		   p.g.pl * sp->pgs_per_pl + p.g.blk * sp->pgs_per_blk + p.g.pg;

	return &ssd->buffered_programs[div_u64(page, sp->pgs_per_oneshotpg)];
}

void ssd_record_buffered_program(struct ssd *ssd, struct ppa p, u64 data_ready, u64 done)
{
	if (ssd->buffered_programs)
		*ssd_buffered_unit(ssd, p) = (struct ssd_buffered_program){ data_ready, done };
}

/* A nonzero pending_ready identifies a mapped page in an unsubmitted host unit. */
u64 ssd_buffer_read_start(struct ssd *ssd, struct ppa p, u64 ready, u64 pending_ready)
{
	const struct ssd_buffered_program *program;

	if (!ssd->buffered_programs)
		return 0;
	if (pending_ready)
		return max(ready, pending_ready);
	program = ssd_buffered_unit(ssd, p);
	ready = max(ready, program->data_ready);
	return ready < program->done ? ready : 0;
}

u64 ssd_advance_buffer_read(struct ssd *ssd, u64 start, struct nvmev_latency_sample *latency)
{
	ssd->buffer_read_pages++;
	return ssd_advance_pcie(ssd, start, ssd->sp.pgsz, latency);
}

/* Write buffer Performance Model
  Y = A + (B * X)
  Y : latency (ns)
  X : transfer size (4KB unit)
  A : fw_wbuf_lat0
  B : fw_wbuf_lat1 + pcie dma transfer
*/
uint64_t ssd_advance_write_buffer(struct ssd *ssd, uint64_t request_time, uint64_t length,
				struct nvmev_latency_sample *latency)
{
	uint64_t nsecs_latest = request_time;
	struct ssdparams *spp = &ssd->sp;

	nsecs_latest += spp->fw_wbuf_lat0;
	nsecs_latest += spp->fw_wbuf_lat1 * DIV_ROUND_UP(length, KB(4));
	nvmev_latency_span(latency, LAT_FIRMWARE, request_time, nsecs_latest);

	nsecs_latest = ssd_advance_pcie(ssd, nsecs_latest, length, latency);

	return nsecs_latest;
}

uint64_t ssd_advance_nand(struct ssd *ssd, struct nand_cmd *ncmd)
{
	int c = ncmd->cmd;
	struct nvmev_latency_sample *latency = ncmd->latency;
	uint64_t cmd_stime = (ncmd->stime == 0) ? __get_ioclock(ssd) : ncmd->stime;
	uint64_t nand_stime, nand_etime;
	uint64_t chnl_stime, chnl_etime;
	uint64_t remaining, xfer_size, completed_time;
	struct ssdparams *spp;
	struct nand_lun *lun;
	struct ssd_channel *ch;
	struct ppa *ppa = ncmd->ppa;
	uint32_t cell;
	NVMEV_DEBUG(
		"SSD: %p, Enter stime: %lld, ch %d lun %d blk %d page %d command %d ppa 0x%llx\n",
		ssd, ncmd->stime, ppa->g.ch, ppa->g.lun, ppa->g.blk, ppa->g.pg, c, ppa->ppa);

	if (ppa->ppa == UNMAPPED_PPA) {
		NVMEV_ERROR("Error ppa 0x%llx\n", ppa->ppa);
		return cmd_stime;
	}

	spp = &ssd->sp;
	lun = get_lun(ssd, ppa);
	ch = get_ch(ssd, ppa);
	cell = get_cell(ssd, ppa);
	remaining = ncmd->xfer_size;

	switch (c) {
	case NAND_READ:
		nvmev_latency_count(latency, LAT_FLASH_READ_COUNT);
		if (ncmd->interleave_pci_dma)
			ssd->data_read_commands++;
		else if (ncmd->type == GC_IO)
			ssd->gc_read_commands++;
		else
			ssd->metadata_read_commands++;
		/* read: perform NAND cmd first */
		nand_stime = max(lun->next_lun_avail_time, cmd_stime);

		if (ncmd->xfer_size == 4096) {
			nand_etime = nand_stime + spp->pg_4kb_rd_lat[cell];
		} else {
			nand_etime = nand_stime + spp->pg_rd_lat[cell];
		}
		nvmev_latency_span(latency, LAT_LUN_QUEUE, cmd_stime, nand_stime);
		nvmev_latency_span(latency, ncmd->type == GC_IO ? LAT_GC_READ : LAT_READ,
				   nand_stime, nand_etime);

		/* read: then data transfer through channel */
		chnl_stime = nand_etime;

		while (remaining) {
			xfer_size = min(remaining, (uint64_t)spp->max_ch_xfer_size);
			chnl_etime = chmodel_request(ch->perf_model, chnl_stime, xfer_size);
			nvmev_latency_span(latency, LAT_NAND_CHANNEL, chnl_stime, chnl_etime);

			if (ncmd->interleave_pci_dma) { /* overlap pci transfer with nand ch transfer*/
				completed_time = ssd_advance_pcie(ssd, chnl_etime, xfer_size,
							  latency);
			} else {
				completed_time = chnl_etime;
			}

			remaining -= xfer_size;
			chnl_stime = chnl_etime;
		}

		lun->next_lun_avail_time = chnl_etime;
		break;

	case NAND_WRITE:
		if (ssd->buffered_programs)
			*ssd_buffered_unit(ssd, *ppa) = (struct ssd_buffered_program){};
		nvmev_latency_count(latency, LAT_FLASH_WRITE_COUNT);
		/* write: transfer data through channel first */
		chnl_stime = max(lun->next_lun_avail_time, cmd_stime);

		chnl_etime = chmodel_request(ch->perf_model, chnl_stime, ncmd->xfer_size);
		nvmev_latency_span(latency, LAT_LUN_QUEUE, cmd_stime, chnl_stime);
		nvmev_latency_span(latency, LAT_NAND_CHANNEL, chnl_stime, chnl_etime);

		/* write: then do NAND program */
		nand_stime = chnl_etime;
		nand_etime = nand_stime + spp->pg_wr_lat;
		nvmev_latency_span(latency, ncmd->type == GC_IO ? LAT_GC_PROGRAM : LAT_PROGRAM,
				   nand_stime, nand_etime);
		lun->next_lun_avail_time = nand_etime;
		completed_time = nand_etime;
		ssd_record_flash_write();
		break;

	case NAND_ERASE:
		if (ssd->buffered_programs) {
			struct ppa first = *ppa;

			first.g.pg = 0;
			memset(ssd_buffered_unit(ssd, first), 0,
			       spp->oneshotpgs_per_blk * sizeof(*ssd->buffered_programs));
		}
		/* erase: only need to advance NAND status */
		nand_stime = max(lun->next_lun_avail_time, cmd_stime);
		nand_etime = nand_stime + spp->blk_er_lat;
		nvmev_latency_span(latency, LAT_LUN_QUEUE, cmd_stime, nand_stime);
		nvmev_latency_span(latency, ncmd->type == GC_IO ? LAT_GC_ERASE : LAT_ERASE,
				   nand_stime, nand_etime);
		lun->next_lun_avail_time = nand_etime;
		completed_time = nand_etime;
		break;

	case NAND_NOP:
		/* no operation: just return last completed time of lun */
		nand_stime = max(lun->next_lun_avail_time, cmd_stime);
		lun->next_lun_avail_time = nand_stime;
		completed_time = nand_stime;
		break;

	default:
		NVMEV_ERROR("Unsupported NAND command: 0x%x\n", c);
		return 0;
	}

	if (ncmd->type == GC_IO)
		nvmev_gc_nand(c, completed_time);
	return completed_time;
}

uint64_t ssd_next_idle_time(struct ssd *ssd)
{
	struct ssdparams *spp = &ssd->sp;
	uint32_t i, j;
	uint64_t latest = __get_ioclock(ssd);

	for (i = 0; i < spp->nchs; i++) {
		struct ssd_channel *ch = &ssd->ch[i];

		for (j = 0; j < spp->luns_per_ch; j++) {
			struct nand_lun *lun = &ch->lun[j];
			latest = max(latest, lun->next_lun_avail_time);
		}
	}

	return latest;
}
