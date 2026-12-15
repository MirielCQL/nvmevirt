// SPDX-License-Identifier: GPL-2.0-only
/* TP-granularity demand mapping. FTL state is owned by the dispatcher. */
#include <linux/overflow.h>
#include <linux/sort.h>
#include <linux/vmalloc.h>

#include "nvmev.h"
#include "dftl.h"

static int dftl_data_gc(struct dftl_ftl *ftl, struct dftl_io_ctx *ctx);
static int dftl_trans_gc(struct dftl_ftl *ftl, struct dftl_io_ctx *ctx);
static int dftl_seal_data_group(struct dftl_ftl *ftl, enum dftl_path path,
				struct dftl_io_ctx *ctx);

static int dftl_bad(struct dftl_ftl *ftl)
{
	ftl->faulted = true;
	return -EUCLEAN;
}

/* Every mapping access, including GC and debug inspection, uses these helpers. */
static int dftl_map_get(struct dftl_ftl *ftl, const struct ppa *payload,
			u32 index, struct ppa *p)
{
	if (index >= ftl->entries_per_tp)
		return dftl_bad(ftl);
	if (ftl->codec) {
		if (ftl->codec->lookup(ftl, payload, index, p))
			return dftl_bad(ftl);
	} else {
		*p = payload[index];
	}
	return 0;
}

static int dftl_map_set(struct dftl_ftl *ftl, struct ppa *payload,
			u32 index, struct ppa p)
{
	if (index >= ftl->entries_per_tp)
		return dftl_bad(ftl);
	if (ftl->codec) {
		if (ftl->codec->set(ftl, payload, index, p))
			return dftl_bad(ftl);
	} else {
		payload[index] = p;
	}
	return 0;
}

static bool dftl_valid_ppa(struct dftl_ftl *ftl, struct ppa p, enum dftl_kind kind)
{
	struct ssdparams *sp = &ftl->ssd->sp;

	return p.ppa != UNMAPPED_PPA && !p.g.rsv && !p.g.pl &&
		p.g.ch < sp->nchs && p.g.lun < sp->luns_per_ch &&
		p.g.blk < sp->blks_per_pl && p.g.pg < sp->pgs_per_blk &&
		((p.g.blk >= ftl->trans_first) == (kind == DFTL_TRANS));
}

/* The general SSD page index is NOT the compact translation backing index. */
static u64 dftl_ppa2pgidx(struct dftl_ftl *ftl, struct ppa p)
{
	struct ssdparams *sp = &ftl->ssd->sp;

	return p.g.ch * sp->pgs_per_ch + p.g.lun * sp->pgs_per_lun +
		p.g.blk * sp->pgs_per_blk + p.g.pg;
}

/* Map an allocation-order cursor to the same interleaving as ConvSSD. */
static struct ppa dftl_line_ppa(struct dftl_ftl *ftl, u32 line, u32 offset)
{
	struct ssdparams *sp = &ftl->ssd->sp;
	u32 group = offset / ftl->group_pages;
	struct ppa p = { .ppa = 0 };

	p.g.blk = line;
	p.g.ch = group % sp->nchs;
	p.g.lun = (group / sp->nchs) % sp->luns_per_ch;
	p.g.pg = (group / sp->tt_luns) * ftl->group_pages + offset % ftl->group_pages;
	return p;
}

static int dftl_tp_slot(struct dftl_ftl *ftl, struct ppa p, u64 *slot)
{
	struct ssdparams *sp = &ftl->ssd->sp;

	if (!dftl_valid_ppa(ftl, p, DFTL_TRANS) || p.g.pg % ftl->group_pages ||
	    p.g.pg + ftl->group_pages > sp->pgs_per_blk)
		return dftl_bad(ftl);
	*slot = (p.g.blk - ftl->trans_first) * sp->pgs_per_line +
		(p.g.ch * sp->luns_per_ch + p.g.lun) * sp->pgs_per_blk + p.g.pg;
	if (*slot + ftl->group_pages > ftl->meta_slots)
		return dftl_bad(ftl);
	return 0;
}

static int dftl_cmp_pri(pqueue_pri_t next, pqueue_pri_t curr)
{
	return next > curr;
}
static pqueue_pri_t dftl_get_pri(void *p) { return ((struct dftl_line *)p)->vpc; }
static void dftl_set_pri(void *p, pqueue_pri_t v) { ((struct dftl_line *)p)->vpc = v; }
static size_t dftl_get_pos(void *p) { return ((struct dftl_line *)p)->pos; }
static void dftl_set_pos(void *p, size_t v) { ((struct dftl_line *)p)->pos = v; }

static int dftl_enqueue_victim(struct dftl_ftl *ftl, struct dftl_line *line)
{
	struct dftl_pool *pool = &ftl->pool[line->kind];

	/* The queue is preallocated for every line in this pool. Never grow it. */
	if (pool->victim->size >= pool->victim->avail)
		return dftl_bad(ftl);
	line->state = DFTL_VICTIM;
	if (pqueue_insert(pool->victim, line))
		return dftl_bad(ftl);
	pool->n_victim++;
	return 0;
}

static int dftl_mark_page(struct dftl_ftl *ftl, struct ppa p, int status)
{
	struct dftl_line *line;
	struct dftl_pool *pool;
	struct nand_block *blk;
	struct nand_page *pg;
	enum dftl_kind kind = p.g.blk >= ftl->trans_first ? DFTL_TRANS : DFTL_DATA;

	if (!dftl_valid_ppa(ftl, p, kind))
		return dftl_bad(ftl);
	line = &ftl->lines[p.g.blk];
	pool = &ftl->pool[kind];
	blk = get_blk(ftl->ssd, &p);
	pg = get_pg(ftl->ssd, &p);
	if (status == PG_VALID) {
		if (pg->status != PG_FREE || line->state != DFTL_ACTIVE)
			return dftl_bad(ftl);
		blk->vpc++;
		line->vpc++;
	} else if (status == PG_INVALID) {
		if (pg->status == PG_VALID) {
			if (!blk->vpc || !line->vpc)
				return dftl_bad(ftl);
			blk->vpc--;
			if (line->state == DFTL_VICTIM)
				pqueue_change_priority(pool->victim, line->vpc - 1, line);
			else
				line->vpc--;
		} else if (pg->status != PG_FREE || line->state != DFTL_ACTIVE) {
			return dftl_bad(ftl);
		}
		blk->ipc++;
		line->ipc++;
	} else {
		return dftl_bad(ftl);
	}
	pg->status = status;
	if (line->state == DFTL_FULL && line->ipc) {
		list_del_init(&line->entry);
		pool->n_full--;
		return dftl_enqueue_victim(ftl, line);
	}
	return 0;
}

static int dftl_prepare_wp(struct dftl_ftl *ftl, enum dftl_path path)
{
	struct dftl_wp *wp = &ftl->wp[path];
	enum dftl_kind kind = path >= DFTL_TRANS_USER ? DFTL_TRANS : DFTL_DATA;
	struct dftl_pool *pool = &ftl->pool[kind];
	bool gc = path == DFTL_DATA_GC || path == DFTL_TRANS_GC;
	struct dftl_line *line;

	if (wp->line)
		return 0;
	if (pool->n_free <= (gc ? 1 : DFTL_LOW_FREE))
		return -ENOSPC;
	line = list_first_entry_or_null(&pool->free, struct dftl_line, entry);
	if (!line || line->state != DFTL_FREE || line->used || line->vpc || line->ipc)
		return dftl_bad(ftl);
	list_del_init(&line->entry);
	pool->n_free--;
	line->state = DFTL_ACTIVE;
	wp->line = line;
	wp->next = 0;
	return 0;
}

static int dftl_advance_wp(struct dftl_ftl *ftl, enum dftl_path path)
{
	struct dftl_wp *wp = &ftl->wp[path];
	struct dftl_line *line = wp->line;
	struct dftl_pool *pool;

	if (!line || line->state != DFTL_ACTIVE || wp->next != line->used)
		return dftl_bad(ftl);
	wp->next++;
	line->used++;
	if (wp->next < ftl->ssd->sp.pgs_per_line)
		return 0;
	if (line->vpc + line->ipc != line->used)
		return dftl_bad(ftl);
	wp->line = NULL; /* Allocate the next line lazily, after a space check. */
	wp->next = 0;
	if (line->ipc)
		return dftl_enqueue_victim(ftl, line);
	pool = &ftl->pool[line->kind];
	line->state = DFTL_FULL;
	list_add_tail(&line->entry, &pool->full);
	pool->n_full++;
	return 0;
}

static u64 dftl_nand(struct dftl_ftl *ftl, struct dftl_io_ctx *ctx, struct ppa p,
		     int cmd, u64 bytes, bool gc, bool blocking, bool pcie)
{
	struct nand_cmd ncmd = {
		.type = gc ? GC_IO : USER_IO,
		.cmd = cmd,
		.xfer_size = bytes,
		.stime = max_t(u64, 1, ctx->ready_ns),
		.interleave_pci_dma = pcie,
		.ppa = &p,
		.latency = &ctx->ret->latency,
	};
	u64 done = ssd_advance_nand(ftl->ssd, &ncmd);

	ctx->ready_ns = max(ctx->ready_ns, done);
	ctx->latest_ns = max(ctx->latest_ns, done);
	ftl->state_ready_ns = max(ftl->state_ready_ns, done);
	if (blocking)
		ctx->blocking_ns = max(ctx->blocking_ns, done);
	return done;
}

static u64 dftl_free_slots(struct dftl_ftl *ftl, enum dftl_kind kind)
{
	u32 first = kind == DFTL_DATA ? DFTL_DATA_USER : DFTL_TRANS_USER;
	u64 slots = (u64)ftl->pool[kind].n_free * ftl->ssd->sp.pgs_per_line;
	u32 i;

	for (i = first; i < first + 2; i++)
		if (ftl->wp[i].line)
			slots += ftl->ssd->sp.pgs_per_line - ftl->wp[i].next;
	return slots;
}

static int dftl_ensure_space(struct dftl_ftl *ftl, enum dftl_kind kind,
			     struct dftl_io_ctx *ctx)
{
	u32 path = kind == DFTL_DATA ? DFTL_DATA_USER : DFTL_TRANS_USER;
	u64 limit = (u64)ftl->pool[kind].n_lines *
		(ftl->ssd->sp.pgs_per_line / ftl->group_pages) + 1;
	int err;

	if (ftl->wp[path].line)
		return 0;
	while (ftl->pool[kind].n_free <= DFTL_LOW_FREE) {
		u64 before = dftl_free_slots(ftl, kind);

		if (!limit--)
			return -ENOSPC;
		err = kind == DFTL_DATA ? dftl_data_gc(ftl, ctx) : dftl_trans_gc(ftl, ctx);
		if (err)
			return err;
		if (dftl_free_slots(ftl, kind) <= before)
			return dftl_bad(ftl);
	}
	return dftl_prepare_wp(ftl, path);
}

static int dftl_seal_data_group(struct dftl_ftl *ftl, enum dftl_path path,
				struct dftl_io_ctx *ctx)
{
	struct dftl_pending_group *pending;
	bool gc = path == DFTL_DATA_GC;
	int err;
	u64 done;

	if (path != DFTL_DATA_USER && path != DFTL_DATA_GC)
		return dftl_bad(ftl);
	pending = &ftl->pending[path];
	if (!pending->used)
		return 0;
	while (pending->used < ftl->group_pages) {
		struct dftl_wp *wp = &ftl->wp[path];
		struct ppa pad;

		if (!wp->line)
			return dftl_bad(ftl);
		pad = dftl_line_ppa(ftl, wp->line->id, wp->next);
		err = dftl_mark_page(ftl, pad, PG_INVALID);
		if (err)
			return err;
		pending->used++;
		ftl->stats.padding_bytes += ftl->ssd->sp.pgsz;
		if (!gc)
			ftl->ssd->data_padding_bytes += ftl->ssd->sp.pgsz;
		err = dftl_advance_wp(ftl, path);
		if (err)
			return err;
	}
	ctx->ready_ns = max(ctx->ready_ns, pending->ready_ns);
	done = dftl_nand(ftl, ctx, pending->first, NAND_WRITE, ftl->tp_bytes, gc, gc, false);
	if (gc)
		ftl->stats.gc_program_bytes += ftl->tp_bytes;
	else {
		ftl->stats.data_program_bytes += ftl->tp_bytes;
		ssd_record_buffered_program(ftl->ssd, pending->first, pending->ready_ns, done);
	}
	ctx->release_bytes += pending->charged_bytes;
	ctx->release_done_ns = max(ctx->release_done_ns, done);
	memset(pending, 0, sizeof(*pending));
	return 0;
}

/* Caller owns a prepared WP. Mapping publication is separate from group program. */
static int dftl_append_data(struct dftl_ftl *ftl, enum dftl_path path, u64 lpn,
			    struct ppa *p, struct dftl_io_ctx *ctx)
{
	struct dftl_wp *wp = &ftl->wp[path];
	struct dftl_pending_group *pending = &ftl->pending[path];
	int err;

	if (!wp->line || pending->used >= ftl->group_pages || lpn >= ftl->logical_pages)
		return dftl_bad(ftl);
	if (path == DFTL_DATA_USER && ctx->unused_reserved_buffer_bytes < ftl->ssd->sp.pgsz)
		return dftl_bad(ftl);
	*p = dftl_line_ppa(ftl, wp->line->id, wp->next);
	if (!pending->used) {
		if (p->g.pg % ftl->group_pages)
			return dftl_bad(ftl);
		pending->first = *p;
	}
	err = dftl_mark_page(ftl, *p, PG_VALID);
	if (err)
		return err;
	ftl->rmap[dftl_ppa2pgidx(ftl, *p)] = lpn;
	pending->used++;
	pending->ready_ns = max(pending->ready_ns, ctx->ready_ns);
	if (path == DFTL_DATA_USER) {
		pending->charged_bytes += ftl->ssd->sp.pgsz;
		ctx->unused_reserved_buffer_bytes -= ftl->ssd->sp.pgsz;
	}
	return dftl_advance_wp(ftl, path);
}

static bool dftl_pending_ppa(struct dftl_ftl *ftl, struct ppa p)
{
	struct dftl_pending_group *pending = &ftl->pending[DFTL_DATA_USER];
	struct ppa base = p;

	base.g.pg -= p.g.pg % ftl->group_pages;
	return pending->used && base.ppa == pending->first.ppa;
}

static int dftl_check_tp(struct dftl_ftl *ftl, u64 tpn, struct ppa p, u64 *slot)
{
	u32 i;
	int err = dftl_tp_slot(ftl, p, slot);

	if (err)
		return err;
	if (tpn >= ftl->n_tpages || ftl->gtd[tpn].flash_ppa.ppa != p.ppa ||
	    ftl->meta_oob[*slot / ftl->group_pages] != tpn)
		return dftl_bad(ftl);
	for (i = 0; i < ftl->group_pages; i++, p.g.pg++)
		if (get_pg(ftl->ssd, &p)->status != PG_VALID)
			return dftl_bad(ftl);
	return 0;
}

static int dftl_read_tp(struct dftl_ftl *ftl, u64 tpn, struct ppa *payload,
			 enum dftl_tp_reason reason, struct dftl_io_ctx *ctx)
{
	struct ppa p;
	u64 slot;
	int err;

	if (tpn >= ftl->n_tpages)
		return dftl_bad(ftl);
	p = ftl->gtd[tpn].flash_ppa;
	err = dftl_check_tp(ftl, tpn, p, &slot);
	if (err)
		return err;
	dftl_nand(ftl, ctx, p, NAND_READ, ftl->tp_bytes,
		   reason == DFTL_TP_DATA_GC || reason == DFTL_TP_TRANS_GC, true, false);
	memcpy(payload, ftl->meta_payload + slot * ftl->ssd->sp.pgsz, ftl->tp_bytes);
	if (ftl->codec && ftl->codec->validate(ftl, payload))
		return dftl_bad(ftl);
	ftl->stats.tp_read[reason]++;
	ftl->stats.tp_read_bytes += ftl->tp_bytes;
	return 0;
}

/* Allocation can relocate the old GTD PPA. This function obtains old AFTER it. */
static int dftl_program_tp(struct dftl_ftl *ftl, u64 tpn, const struct ppa *payload,
			    enum dftl_path path, enum dftl_tp_reason reason,
			    struct dftl_io_ctx *ctx)
{
	struct dftl_wp *wp = &ftl->wp[path];
	struct ppa p, old, iter;
	u64 slot, old_slot;
	u32 i;
	int err;

	if (tpn >= ftl->n_tpages || (path != DFTL_TRANS_USER && path != DFTL_TRANS_GC))
		return dftl_bad(ftl);
	if (ftl->codec && ftl->codec->validate(ftl, payload))
		return dftl_bad(ftl);
	if (path == DFTL_TRANS_USER) {
		err = dftl_ensure_space(ftl, DFTL_TRANS, ctx);
		if (err)
			return err;
	} else {
		err = dftl_prepare_wp(ftl, path);
		if (err)
			return err;
	}
	p = dftl_line_ppa(ftl, wp->line->id, wp->next);
	err = dftl_tp_slot(ftl, p, &slot);
	if (err)
		return err;
	old = ftl->gtd[tpn].flash_ppa;
	if (old.ppa != UNMAPPED_PPA) {
		err = dftl_check_tp(ftl, tpn, old, &old_slot);
		if (err)
			return err;
	}
	iter = p;
	for (i = 0; i < ftl->group_pages; i++, iter.g.pg++)
		if (get_pg(ftl->ssd, &iter)->status != PG_FREE)
			return dftl_bad(ftl);
	dftl_nand(ftl, ctx, p, NAND_WRITE, ftl->tp_bytes,
		   reason == DFTL_TP_DATA_GC || reason == DFTL_TP_TRANS_GC, true, false);
	memcpy(ftl->meta_payload + slot * ftl->ssd->sp.pgsz, payload, ftl->tp_bytes);
	ftl->meta_oob[slot / ftl->group_pages] = tpn;
	iter = p;
	for (i = 0; i < ftl->group_pages; i++, iter.g.pg++) {
		err = dftl_mark_page(ftl, iter, PG_VALID);
		if (err)
			return err;
		err = dftl_advance_wp(ftl, path);
		if (err)
			return err;
	}
	ftl->gtd[tpn].flash_ppa = p;
	if (old.ppa != UNMAPPED_PPA) {
		for (i = 0; i < ftl->group_pages; i++, old.g.pg++) {
			err = dftl_mark_page(ftl, old, PG_INVALID);
			if (err)
				return err;
		}
	}
	ftl->stats.tp_write[reason]++;
	ftl->stats.tp_program_bytes += ftl->tp_bytes;
	return 0;
}

static int dftl_writeback_tp(struct dftl_ftl *ftl, struct dftl_cmt_page *f,
			      enum dftl_tp_reason reason, struct dftl_io_ctx *ctx)
{
	int err;

	if (!f->valid || !f->dirty)
		return 0;
	f->pins++;
	/* All mappings in this frame must reference data already submitted to NAND. */
	err = dftl_seal_data_group(ftl, DFTL_DATA_USER, ctx);
	ctx->blocking_ns = max(ctx->blocking_ns, ctx->ready_ns);
	if (!err)
		err = dftl_program_tp(ftl, f->tpn, f->entries, DFTL_TRANS_USER, reason, ctx);
	if (!err)
		f->dirty = false;
	f->pins--;
	return err;
}

static int dftl_cmt_get(struct dftl_ftl *ftl, u64 tpn, struct dftl_cmt_page **result,
			 struct dftl_io_ctx *ctx)
{
	struct dftl_cmt_page *f = NULL, *iter;
	int err;

	if (tpn >= ftl->n_tpages)
		return dftl_bad(ftl);
	if (ftl->gtd[tpn].cached) {
		f = ftl->gtd[tpn].cached;
		if (!f->valid || f->tpn != tpn)
			return dftl_bad(ftl);
		ftl->stats.cmt_hit++;
		list_move(&f->lru, &ftl->lru);
		*result = f;
		return 0;
	}
	ftl->stats.cmt_miss++;
	/* Unused frames are at the tail until first used. All frames are preallocated. */
	list_for_each_entry_reverse(iter, &ftl->lru, lru) {
		if (!iter->pins) {
			f = iter;
			break;
		}
	}
	if (!f)
		return dftl_bad(ftl);
	if (f->valid) {
		if (f->dirty) {
			err = dftl_writeback_tp(ftl, f, DFTL_TP_EVICT, ctx);
			if (err)
				return err;
			ftl->stats.evict_dirty++;
		} else {
			ftl->stats.evict_clean++;
		}
		ftl->gtd[f->tpn].cached = NULL;
		f->valid = false;
	}
	if (ftl->gtd[tpn].flash_ppa.ppa == UNMAPPED_PPA) {
		if (ftl->codec) {
			err = ftl->codec->empty(ftl, f->entries);
			if (err)
				return dftl_bad(ftl);
		} else {
			memset(f->entries, 0xff, ftl->tp_bytes);
		}
		ftl->stats.unallocated_miss++;
	} else {
		err = dftl_read_tp(ftl, tpn, f->entries, DFTL_TP_HOST, ctx);
		if (err)
			return err;
	}
	f->tpn = tpn;
	f->valid = true;
	f->dirty = false;
	ftl->gtd[tpn].cached = f;
	list_move(&f->lru, &ftl->lru);
	*result = f;
	return 0;
}

static int dftl_gc_victim(struct dftl_ftl *ftl, enum dftl_kind kind,
			  struct dftl_line **result)
{
	struct dftl_pool *pool = &ftl->pool[kind];
	struct dftl_line *line = pqueue_peek(pool->victim);
	u64 available, needed;
	u32 gc_path = kind == DFTL_DATA ? DFTL_DATA_GC : DFTL_TRANS_GC;
	struct dftl_wp *wp = &ftl->wp[gc_path];

	if (!line || line->vpc > ftl->ssd->sp.pgs_per_line - ftl->group_pages)
		return -ENOSPC;
	if (line->kind != kind || line->state != DFTL_VICTIM ||
	    line->used != ftl->ssd->sp.pgs_per_line ||
	    line->vpc + line->ipc != line->used)
		return dftl_bad(ftl);
	if (!pool->n_free)
		return -ENOSPC;
	needed = round_up((u64)line->vpc, (u64)ftl->group_pages);
	available = (u64)(pool->n_free - 1) * ftl->ssd->sp.pgs_per_line;
	if (wp->line)
		available += ftl->ssd->sp.pgs_per_line - wp->next;
	if (available < needed)
		return -ENOSPC;
	pqueue_pop(pool->victim);
	pool->n_victim--;
	line->pos = 0;
	line->state = DFTL_GC_BUSY;
	*result = line;
	return 0;
}

static int dftl_erase_line(struct dftl_ftl *ftl, struct dftl_line *line,
			   struct dftl_io_ctx *ctx)
{
	struct ssdparams *sp = &ftl->ssd->sp;
	struct dftl_pool *pool = &ftl->pool[line->kind];
	u32 ch, lun, pg;

	if (line->state != DFTL_GC_BUSY || line->vpc || line->ipc != sp->pgs_per_line)
		return dftl_bad(ftl);
	for (ch = 0; ch < sp->nchs; ch++) {
		for (lun = 0; lun < sp->luns_per_ch; lun++) {
			struct ppa p = { .ppa = 0 };
			struct nand_block *blk;

			p.g.ch = ch;
			p.g.lun = lun;
			p.g.blk = line->id;
			blk = get_blk(ftl->ssd, &p);
			if (blk->vpc || blk->ipc != sp->pgs_per_blk)
				return dftl_bad(ftl);
			/* ready includes destination programs and every required TP commit. */
			dftl_nand(ftl, ctx, p, NAND_ERASE, 0, true, true, false);
			for (pg = 0; pg < sp->pgs_per_blk; pg++) {
				if (blk->pg[pg].status != PG_INVALID)
					return dftl_bad(ftl);
				blk->pg[pg].status = PG_FREE;
				p.g.pg = pg;
				ftl->rmap[dftl_ppa2pgidx(ftl, p)] = INVALID_LPN;
			}
			blk->vpc = blk->ipc = 0;
			blk->erase_cnt++;
		}
	}
	if (line->kind == DFTL_TRANS)
		memset(ftl->meta_oob + (u64)(line->id - ftl->trans_first) *
			(sp->pgs_per_line / ftl->group_pages), 0xff,
			(sp->pgs_per_line / ftl->group_pages) * sizeof(u64));
	line->vpc = line->ipc = line->used = 0;
	line->state = DFTL_FREE;
	list_add_tail(&line->entry, &pool->free);
	pool->n_free++;
	return 0;
}

static int dftl_delta_cmp(const void *a, const void *b)
{
	const struct dftl_gc_delta *x = a, *y = b;

	return (x->lpn > y->lpn) - (x->lpn < y->lpn);
}

static int dftl_apply_gc_deltas(struct dftl_ftl *ftl, struct dftl_io_ctx *ctx)
{
	u32 i = 0, j, k;
	int err;

	sort(ftl->deltas, ftl->nr_deltas, sizeof(*ftl->deltas), dftl_delta_cmp, NULL);
	ftl->stats.gc_update_batches++;
	while (i < ftl->nr_deltas) {
		u64 tpn = ftl->deltas[i].lpn / ftl->entries_per_tp;
		struct dftl_cmt_page *f = ftl->gtd[tpn].cached;
		struct ppa *payload;

		for (j = i + 1; j < ftl->nr_deltas; j++)
			if (ftl->deltas[j].lpn / ftl->entries_per_tp != tpn)
				break;
		if (f) {
			if (!f->valid || f->tpn != tpn)
				return dftl_bad(ftl);
			payload = f->entries;
		} else {
			if (ftl->gtd[tpn].flash_ppa.ppa == UNMAPPED_PPA)
				return dftl_bad(ftl);
			err = dftl_read_tp(ftl, tpn, ftl->tp_bounce, DFTL_TP_DATA_GC, ctx);
			if (err)
				return err;
			payload = ftl->tp_bounce;
		}
		/* Check the whole batch before changing any entry in this TP. */
		for (k = i; k < j; k++) {
			struct dftl_gc_delta *d = &ftl->deltas[k];
			struct ppa mapped;

			err = dftl_map_get(ftl, payload, d->lpn % ftl->entries_per_tp, &mapped);
			if (err)
				return err;
			if ((k && d->lpn == ftl->deltas[k - 1].lpn) ||
			    mapped.ppa != d->old_ppa.ppa ||
			    get_pg(ftl->ssd, &d->old_ppa)->status != PG_VALID ||
			    get_pg(ftl->ssd, &d->new_ppa)->status != PG_VALID)
				return dftl_bad(ftl);
		}
		for (k = i; k < j; k++) {
			err = dftl_map_set(ftl, payload, ftl->deltas[k].lpn % ftl->entries_per_tp,
					   ftl->deltas[k].new_ppa);
			if (err)
				return err;
		}
		if (f) {
			/* No cache lookup, eviction or host-LRU promotion inside GC. */
			f->dirty = true;
		} else {
			/* TRANS GC uses a different bounce and may change the old GTD PPA. */
			err = dftl_program_tp(ftl, tpn, payload, DFTL_TRANS_USER, DFTL_TP_DATA_GC, ctx);
			if (err)
				return err;
		}
		for (k = i; k < j; k++) {
			struct ppa old = ftl->deltas[k].old_ppa;

			err = dftl_mark_page(ftl, old, PG_INVALID);
			if (err)
				return err;
			ftl->rmap[dftl_ppa2pgidx(ftl, old)] = INVALID_LPN;
		}
		ftl->stats.gc_update_tps++;
		i = j;
	}
	return 0;
}

static int dftl_data_gc(struct dftl_ftl *ftl, struct dftl_io_ctx *ctx)
{
	struct ssdparams *sp = &ftl->ssd->sp;
	struct dftl_line *victim;
	u32 offset, i, moved, programmed;
	struct nvmev_gc_event event;
	u64 blocking_start, free_before;
	int err;

	if (ftl->data_gc_running || ftl->trans_gc_running || ftl->nr_deltas ||
	    ftl->pending[DFTL_DATA_GC].used)
		return dftl_bad(ftl);
	err = dftl_seal_data_group(ftl, DFTL_DATA_USER, ctx);
	if (err)
		return err;
	ctx->blocking_ns = max(ctx->blocking_ns, ctx->ready_ns);
	err = dftl_gc_victim(ftl, DFTL_DATA, &victim);
	if (err)
		return err;
	nvmev_gc_begin(&event, ftl->partition_id, GC_DATA, ctx->ready_ns);
	event.victims = 1;
	event.victim_ids[0] = victim->id;
	event.valid_bytes = (u64)victim->vpc * sp->pgsz;
	blocking_start = max(ctx->ready_ns, ctx->blocking_ns);
	free_before = dftl_free_slots(ftl, DFTL_DATA);
	ftl->data_gc_running = true;
	moved = victim->vpc;
	programmed = round_up(moved, ftl->group_pages);
	for (offset = 0; offset < sp->pgs_per_line; offset += ftl->group_pages) {
		struct ppa first = dftl_line_ppa(ftl, victim->id, offset);
		struct ppa p = first;
		u32 valid = 0;

		for (i = 0; i < ftl->group_pages; i++, p.g.pg++) {
			int status = get_pg(ftl->ssd, &p)->status;

			if (status == PG_FREE) {
				err = dftl_bad(ftl);
				goto out;
			}
			valid += status == PG_VALID;
		}
		if (!valid)
			continue;
		dftl_nand(ftl, ctx, first, NAND_READ, (u64)valid * sp->pgsz, true, true, false);
		ftl->stats.gc_read_bytes += (u64)valid * sp->pgsz;
		p = first;
		for (i = 0; i < ftl->group_pages; i++, p.g.pg++) {
			struct dftl_gc_delta *d;
			u64 lpn;

			if (get_pg(ftl->ssd, &p)->status != PG_VALID)
				continue;
			lpn = ftl->rmap[dftl_ppa2pgidx(ftl, p)];
			if (lpn >= ftl->logical_pages || ftl->nr_deltas >= sp->pgs_per_line) {
				err = dftl_bad(ftl);
				goto out;
			}
			err = dftl_prepare_wp(ftl, DFTL_DATA_GC);
			if (err)
				goto out;
			d = &ftl->deltas[ftl->nr_deltas];
			d->lpn = lpn;
			d->old_ppa = p;
			err = dftl_append_data(ftl, DFTL_DATA_GC, lpn, &d->new_ppa, ctx);
			if (err)
				goto out;
			ftl->nr_deltas++;
			event.data_bytes += sp->pgsz;
			if (ftl->pending[DFTL_DATA_GC].used == ftl->group_pages) {
				err = dftl_seal_data_group(ftl, DFTL_DATA_GC, ctx);
				if (err)
					goto out;
			}
		}
	}
	if (ftl->nr_deltas != moved) {
		err = dftl_bad(ftl);
		goto out;
	}
	err = dftl_seal_data_group(ftl, DFTL_DATA_GC, ctx);
	if (err)
		goto out;
	err = dftl_apply_gc_deltas(ftl, ctx);
	if (err)
		goto out;
	err = dftl_erase_line(ftl, victim, ctx);
	if (!err) {
		ftl->stats.data_gc_runs++;
		ftl->stats.data_gc_moved += moved;
		ftl->stats.reclaimed_pages += sp->pgs_per_line - programmed;
		ftl->nr_deltas = 0;
	}
out:
	/* On failure keep the GC_BUSY source/deltas intact and stop further I/O. */
	if (err)
		ftl->faulted = true;
	event.lines = !err;
	event.net_bytes = ((s64)dftl_free_slots(ftl, DFTL_DATA) - (s64)free_before) * sp->pgsz;
	nvmev_gc_end(&event, err, ctx->ready_ns,
		     max(ctx->blocking_ns, blocking_start) - blocking_start);
	ftl->data_gc_running = false;
	return err;
}

static int dftl_trans_gc(struct dftl_ftl *ftl, struct dftl_io_ctx *ctx)
{
	struct ssdparams *sp = &ftl->ssd->sp;
	struct dftl_line *victim;
	u32 offset, i, moved = 0;
	struct nvmev_gc_event event;
	u64 blocking_start, free_before;
	int err;

	if (ftl->trans_gc_running)
		return dftl_bad(ftl);
	err = dftl_gc_victim(ftl, DFTL_TRANS, &victim);
	if (err)
		return err;
	nvmev_gc_begin(&event, ftl->partition_id, GC_TRANSLATION, ctx->ready_ns);
	event.victims = 1;
	event.victim_ids[0] = victim->id;
	event.valid_bytes = (u64)victim->vpc * sp->pgsz;
	blocking_start = max(ctx->ready_ns, ctx->blocking_ns);
	free_before = dftl_free_slots(ftl, DFTL_TRANS);
	ftl->trans_gc_running = true;
	for (offset = 0; offset < sp->pgs_per_line; offset += ftl->group_pages) {
		struct ppa p = dftl_line_ppa(ftl, victim->id, offset);
		struct ppa iter = p;
		int status = get_pg(ftl->ssd, &p)->status;
		u64 slot, tpn;

		for (i = 0; i < ftl->group_pages; i++, iter.g.pg++) {
			if (status == PG_FREE || get_pg(ftl->ssd, &iter)->status != status) {
				err = dftl_bad(ftl);
				goto out;
			}
		}
		if (status == PG_INVALID)
			continue;
		err = dftl_tp_slot(ftl, p, &slot);
		if (err)
			goto out;
		tpn = ftl->meta_oob[slot / ftl->group_pages];
		if (tpn >= ftl->n_tpages || ftl->gtd[tpn].flash_ppa.ppa != p.ppa) {
			err = dftl_bad(ftl);
			goto out;
		}
		err = dftl_read_tp(ftl, tpn, ftl->trans_gc_bounce, DFTL_TP_TRANS_GC, ctx);
		if (err)
			goto out;
		/* Does not consult or modify the cached (possibly newer, dirty) payload. */
		err = dftl_program_tp(ftl, tpn, ftl->trans_gc_bounce, DFTL_TRANS_GC,
				      DFTL_TP_TRANS_GC, ctx);
		if (err)
			goto out;
		moved++;
		event.mapping_bytes += ftl->tp_bytes;
	}
	err = dftl_erase_line(ftl, victim, ctx);
	if (!err) {
		ftl->stats.trans_gc_runs++;
		ftl->stats.trans_gc_moved += moved;
	}
out:
	if (err)
		ftl->faulted = true;
	event.lines = !err;
	event.net_bytes = ((s64)dftl_free_slots(ftl, DFTL_TRANS) - (s64)free_before) * sp->pgsz;
	nvmev_gc_end(&event, err, ctx->ready_ns,
		     max(ctx->blocking_ns, blocking_start) - blocking_start);
	ftl->trans_gc_running = false;
	return err;
}

static int dftl_plan_layout(struct dftl_ftl *ftl, const struct ssdparams *sp,
			    u64 logical_pages, u64 cache_entries, u64 *cursor,
			    u64 physical_size, void *mapped)
{
	u64 trans_lines, groups, bytes, payload, oob, end, cap;

	ftl->logical_pages = logical_pages;
	ftl->group_pages = sp->pgs_per_oneshotpg;
	ftl->tp_bytes = (u32)sp->pgsz * ftl->group_pages;
	if (!logical_pages || !is_power_of_2(ftl->group_pages) ||
	    sp->pgs_per_flashpg != ftl->group_pages || sp->pls_per_lun != 1 ||
	    sp->pgs_per_line % ftl->group_pages ||
	    ftl->tp_bytes % sizeof(struct ppa) || sp->pgs_per_line > U32_MAX ||
	    sp->write_buffer_size < (PAGE_SIZE << MDTS) + (u64)sp->pgsz +
		(u64)SSD_PARTITIONS * (ftl->group_pages - 1) * sp->pgsz)
		return -EINVAL;
	ftl->entries_per_tp = ftl->codec ? ftl->codec->entries(ftl->tp_bytes) :
		ftl->tp_bytes / sizeof(struct ppa);
	if (!ftl->entries_per_tp)
		return -EINVAL;
	ftl->scratch_bytes = ftl->codec ? PAGE_ALIGN(ftl->tp_bytes) : 0;
	ftl->n_tpages = DIV_ROUND_UP_ULL(logical_pages, ftl->entries_per_tp);
	groups = sp->pgs_per_line / ftl->group_pages;
	trans_lines = max_t(u64, 5, DIV_ROUND_UP_ULL(2 * ftl->n_tpages, groups) + 2);
	/* Closed TRANS lines must contain an invalid group at the low watermark. */
	while (trans_lines < sp->tt_lines &&
	       ftl->n_tpages >= (trans_lines - 2 - DFTL_LOW_FREE) * groups)
		trans_lines++;
	if (trans_lines + 2 + DFTL_LOW_FREE >= sp->tt_lines)
		return -ENOSPC;
	ftl->trans_first = sp->tt_lines - trans_lines;
	if (logical_pages >= (u64)(ftl->trans_first - 2 - DFTL_LOW_FREE) *
			      (sp->pgs_per_line - ftl->group_pages + 1))
		return -ENOSPC;
	ftl->pool[DFTL_DATA].n_lines = ftl->trans_first;
	ftl->pool[DFTL_TRANS].n_lines = trans_lines;
	if (check_mul_overflow(trans_lines, (u64)sp->pgs_per_line, &ftl->meta_slots) ||
	    check_mul_overflow(ftl->meta_slots, (u64)sp->pgsz, &payload) ||
	    check_mul_overflow(ftl->meta_slots / ftl->group_pages, (u64)sizeof(u64), &oob))
		return -EOVERFLOW;
	/* Namespace starts need not be page aligned. Align the actual address. */
	bytes = -((unsigned long)mapped + *cursor) & ((u64)sp->pgsz - 1);
	if (check_add_overflow(*cursor, bytes, &end))
		return -EOVERFLOW;
	*cursor = end;
	if (check_add_overflow(*cursor, payload, &end) ||
	    check_add_overflow(end, oob, &end) || end > physical_size)
		return -ENOSPC;
	ftl->meta_payload = (u8 *)mapped + *cursor;
	ftl->meta_oob = (u64 *)(ftl->meta_payload + payload);
	ftl->meta_bytes = payload + oob;
	*cursor = end;

	cap = min_t(u64, U32_MAX, min_t(u64, ftl->n_tpages,
				       div_u64(cache_entries, ftl->entries_per_tp)));
	if (!cap)
		return -ENOSPC;
	ftl->cache_entries = cache_entries;
	ftl->cmt_capacity = cap;
	return 0;
}

static int dftl_init_ftl(struct dftl_ftl *ftl)
{
	struct ssdparams *sp = &ftl->ssd->sp;
	u64 i;
	u32 kind;

	INIT_LIST_HEAD(&ftl->lru);
	if (ftl->codec)
		ftl->mapping_scratch = vzalloc(ftl->scratch_bytes);
	ftl->gtd = vzalloc(array_size(ftl->n_tpages, sizeof(*ftl->gtd)));
	ftl->frames = vzalloc(array_size(ftl->cmt_capacity, sizeof(*ftl->frames)));
	ftl->cmt_payload = vzalloc(array_size(ftl->cmt_capacity, ftl->tp_bytes));
	ftl->rmap = vmalloc(array_size(sp->tt_pgs, sizeof(*ftl->rmap)));
	ftl->lines = kvcalloc(sp->tt_lines, sizeof(*ftl->lines), GFP_KERNEL);
	ftl->tp_bounce = kvmalloc(ftl->tp_bytes, GFP_KERNEL);
	ftl->trans_gc_bounce = kvmalloc(ftl->tp_bytes, GFP_KERNEL);
	ftl->deltas = kvmalloc_array(sp->pgs_per_line, sizeof(*ftl->deltas), GFP_KERNEL);
	if ((ftl->codec && !ftl->mapping_scratch) || !ftl->gtd || !ftl->frames ||
	    !ftl->cmt_payload || !ftl->rmap || !ftl->lines || !ftl->tp_bounce ||
	    !ftl->trans_gc_bounce || !ftl->deltas)
		return -ENOMEM;
	memset(ftl->rmap, 0xff, array_size(sp->tt_pgs, sizeof(*ftl->rmap)));
	memset(ftl->meta_oob, 0xff, ftl->meta_slots / ftl->group_pages * sizeof(u64));
	for (i = 0; i < ftl->n_tpages; i++)
		ftl->gtd[i].flash_ppa.ppa = UNMAPPED_PPA;
	for (i = 0; i < ftl->cmt_capacity; i++) {
		struct dftl_cmt_page *f = &ftl->frames[i];

		f->entries = (struct ppa *)((u8 *)ftl->cmt_payload + i * ftl->tp_bytes);
		f->tpn = U64_MAX;
		INIT_LIST_HEAD(&f->lru);
		list_add_tail(&f->lru, &ftl->lru);
	}
	for (kind = 0; kind < DFTL_NR_KINDS; kind++) {
		struct dftl_pool *pool = &ftl->pool[kind];

		INIT_LIST_HEAD(&pool->free);
		INIT_LIST_HEAD(&pool->full);
		pool->victim = pqueue_init(pool->n_lines, dftl_cmp_pri, dftl_get_pri,
					   dftl_set_pri, dftl_get_pos, dftl_set_pos);
		if (!pool->victim)
			return -ENOMEM;
	}
	for (i = 0; i < sp->tt_lines; i++) {
		struct dftl_line *line = &ftl->lines[i];

		line->id = i;
		line->kind = i >= ftl->trans_first ? DFTL_TRANS : DFTL_DATA;
		line->state = DFTL_FREE;
		INIT_LIST_HEAD(&line->entry);
		list_add_tail(&line->entry, &ftl->pool[line->kind].free);
		ftl->pool[line->kind].n_free++;
	}
	/* WPs start empty and acquire different lines lazily, preserving GC reserves. */
	NVMEV_INFO("%s part %u: LPN=%llu TP=%llu frames=%u cache_entries=%llu/%llu backing=%llu bytes\n",
		   ftl->codec ? ftl->codec->name : "DFTL",
		   ftl->partition_id, ftl->logical_pages, ftl->n_tpages, ftl->cmt_capacity,
		   (u64)ftl->cmt_capacity * ftl->entries_per_tp, ftl->cache_entries,
		   ftl->meta_bytes);
	return 0;
}

static void dftl_remove_ftl(struct dftl_ftl *ftl)
{
	u32 k;

	for (k = 0; k < DFTL_NR_KINDS; k++)
		if (ftl->pool[k].victim)
			pqueue_free(ftl->pool[k].victim);
	kvfree(ftl->deltas);
	kvfree(ftl->trans_gc_bounce);
	kvfree(ftl->tp_bounce);
	kvfree(ftl->lines);
	vfree(ftl->rmap);
	vfree(ftl->mapping_scratch);
	vfree(ftl->cmt_payload);
	vfree(ftl->frames);
	vfree(ftl->gtd);
}

static void dftl_remove_parts(struct dftl_ftl *ftls, u32 nr_parts)
{
	u32 i;

	/* Detach aliases before freeing the owner, including partial init failures. */
	for (i = 1; i < nr_parts; i++) {
		if (!ftls[i].ssd || !ftls[0].ssd)
			continue;
		if (ftls[i].ssd->pcie == ftls[0].ssd->pcie)
			ftls[i].ssd->pcie = NULL;
		if (ftls[i].ssd->write_buffer == ftls[0].ssd->write_buffer)
			ftls[i].ssd->write_buffer = NULL;
	}
	for (i = 0; i < nr_parts; i++) {
		dftl_remove_ftl(&ftls[i]);
		ssd_remove(ftls[i].ssd);
		kfree(ftls[i].ssd);
	}
	kfree(ftls);
}

int nvmev_demand_init_namespace(struct nvmev_ns *ns,
			       const struct nvmev_ftl_init_args *args,
			       const struct dftl_mapping_codec *codec)
{
	struct ssdparams sp;
	struct dftl_ftl *ftls;
	u64 size = nvmev_dftl_logical_size(args->physical_size);
	u64 n = DIV_ROUND_UP_ULL(BYTE_TO_LBA(size), 4096 / LBA_SIZE);
	u64 cache_entries = nvmev_ftl_cache_entries(args->physical_size);
	u64 cursor = size;
	u32 i;
	int err;

	err = ssd_init_params(&sp, args->physical_size, SSD_PARTITIONS);
	if (err)
		return err;
	ftls = kcalloc(SSD_PARTITIONS, sizeof(*ftls), GFP_KERNEL);
	if (!ftls)
		return -ENOMEM;
	/* Layout and budget all partitions before constructing any SSD instance. */
	for (i = 0; i < SSD_PARTITIONS; i++) {
		ftls[i].partition_id = i;
		ftls[i].codec = codec;
		err = dftl_plan_layout(&ftls[i], &sp,
				       n / SSD_PARTITIONS + (i < n % SSD_PARTITIONS),
				       cache_entries / SSD_PARTITIONS + (i < cache_entries % SSD_PARTITIONS),
				       &cursor, args->physical_size, args->mapped_addr);
		if (err)
			goto fail;
	}
	for (i = 0; i < SSD_PARTITIONS; i++) {
		ftls[i].ssd = kzalloc(sizeof(*ftls[i].ssd), GFP_KERNEL);
		if (!ftls[i].ssd) {
			err = -ENOMEM;
			goto fail;
		}
		err = ssd_init(ftls[i].ssd, &sp, args->cpu_nr_dispatcher);
		if (err)
			goto fail;
		if (i) {
			kfree(ftls[i].ssd->pcie->perf_model);
			kfree(ftls[i].ssd->pcie);
			kfree(ftls[i].ssd->write_buffer);
			ftls[i].ssd->pcie = ftls[0].ssd->pcie;
			ftls[i].ssd->write_buffer = ftls[0].ssd->write_buffer;
		}
		err = dftl_init_ftl(&ftls[i]);
		if (err)
			goto fail;
	}
	ns->id = args->id;
	ns->mapped = args->mapped_addr;
	ns->size = size;
	ns->csi = NVME_CSI_NVM;
	ns->nr_parts = SSD_PARTITIONS;
	ns->ftls = ftls;
	return 0;
fail:
	NVMEV_ERROR("%s initialization rejected: %d\n", codec ? codec->name : "DFTL", err);
	dftl_remove_parts(ftls, SSD_PARTITIONS);
	return err;
}

void nvmev_demand_remove_namespace(struct nvmev_ns *ns)
{
	dftl_remove_parts(ns->ftls, ns->nr_parts);
	ns->ftls = NULL;
}

/* Debug inspection only: never used to answer host cache misses or update LRU. */
static int dftl_verify_lookup(struct dftl_ftl *ftl, u64 lpn, struct ppa *p)
{
	u64 tpn = lpn / ftl->entries_per_tp, slot;
	struct dftl_cmt_page *f = ftl->gtd[tpn].cached;
	int err;

	if (f) {
		if (!f->valid || f->tpn != tpn)
			return dftl_bad(ftl);
		return dftl_map_get(ftl, f->entries, lpn % ftl->entries_per_tp, p);
	}
	if (ftl->gtd[tpn].flash_ppa.ppa == UNMAPPED_PPA) {
		p->ppa = UNMAPPED_PPA;
		return 0;
	}
	err = dftl_check_tp(ftl, tpn, ftl->gtd[tpn].flash_ppa, &slot);
	if (err)
		return err;
	memcpy(ftl->tp_bounce, ftl->meta_payload + slot * ftl->ssd->sp.pgsz, ftl->tp_bytes);
	return dftl_map_get(ftl, ftl->tp_bounce, lpn % ftl->entries_per_tp, p);
}

static int dftl_verify_mapping(struct dftl_ftl *ftl)
{
	struct ssdparams *sp = &ftl->ssd->sp;
	u64 tpn, lpn, slot;
	u32 i, ch, lun, pg, k, frames = 0;
	u32 states[DFTL_NR_KINDS][DFTL_GC_BUSY + 1] = { };
	struct dftl_cmt_page *f;
	int err;

	if (ftl->faulted || ftl->data_gc_running || ftl->trans_gc_running ||
	    ftl->nr_deltas || ftl->pending[DFTL_DATA_GC].used ||
	    (u64)ftl->cmt_capacity * ftl->entries_per_tp > ftl->cache_entries)
		return dftl_bad(ftl);
	list_for_each_entry(f, &ftl->lru, lru) {
		if (++frames > ftl->cmt_capacity)
			return dftl_bad(ftl);
	}
	if (frames != ftl->cmt_capacity)
		return dftl_bad(ftl);
	for (i = 0; i < ftl->cmt_capacity; i++) {
		f = &ftl->frames[i];
		if (f->pins || f->entries != (struct ppa *)((u8 *)ftl->cmt_payload +
							 (u64)i * ftl->tp_bytes) ||
		    (f->valid && (f->tpn >= ftl->n_tpages || ftl->gtd[f->tpn].cached != f)) ||
		    (!f->valid && f->dirty))
			return dftl_bad(ftl);
	}
	/* Forward mapping scan, one TP at a time, without allocating an L2P oracle. */
	for (tpn = 0; tpn < ftl->n_tpages; tpn++) {
		struct ppa flash = ftl->gtd[tpn].flash_ppa;
		struct ppa *payload = NULL;

		f = ftl->gtd[tpn].cached;
		if (f && ((unsigned long)f < (unsigned long)ftl->frames ||
			  (unsigned long)f >= (unsigned long)(ftl->frames + ftl->cmt_capacity) ||
			  ((unsigned long)f - (unsigned long)ftl->frames) % sizeof(*f) ||
			  !f->valid || f->tpn != tpn))
			return dftl_bad(ftl);
		if (flash.ppa != UNMAPPED_PPA) {
			err = dftl_check_tp(ftl, tpn, flash, &slot);
			if (err)
				return err;
			memcpy(ftl->tp_bounce, ftl->meta_payload + slot * sp->pgsz, ftl->tp_bytes);
			payload = ftl->tp_bounce;
			if (f && !f->dirty && memcmp(f->entries, payload, ftl->tp_bytes))
				return dftl_bad(ftl);
		}
		if (f)
			payload = f->entries; /* A dirty resident TP is the current authority. */
		if (payload && ftl->codec && ftl->codec->validate(ftl, payload))
			return dftl_bad(ftl);
		for (i = 0; payload && i < ftl->entries_per_tp; i++) {
			struct ppa p;

			err = dftl_map_get(ftl, payload, i, &p);
			if (err)
				return err;
			lpn = tpn * ftl->entries_per_tp + i;
			if (p.ppa == UNMAPPED_PPA)
				continue;
			if (lpn >= ftl->logical_pages ||
			    (f && !f->dirty && flash.ppa == UNMAPPED_PPA) ||
			    !dftl_valid_ppa(ftl, p, DFTL_DATA) ||
			    get_pg(ftl->ssd, &p)->status != PG_VALID ||
			    ftl->rmap[dftl_ppa2pgidx(ftl, p)] != lpn)
				return dftl_bad(ftl);
		}
	}
	for (i = 0; i < sp->tt_lines; i++) {
		struct dftl_line *line = &ftl->lines[i];
		u32 vpc = 0, ipc = 0, owners = 0;

		if (line->id != i || line->state < DFTL_FREE ||
		    line->state >= DFTL_GC_BUSY ||
		    line->kind != (i >= ftl->trans_first ? DFTL_TRANS : DFTL_DATA) ||
		    line->used > sp->pgs_per_line)
			return dftl_bad(ftl);
		states[line->kind][line->state]++;
		for (k = 0; k < ARRAY_SIZE(ftl->wp); k++) {
			if (ftl->wp[k].line == line) {
				if (ftl->wp[k].next != line->used ||
				    (k >= DFTL_TRANS_USER) != (line->kind == DFTL_TRANS))
					return dftl_bad(ftl);
				owners++;
			}
		}
		if ((line->state == DFTL_ACTIVE && owners != 1) ||
		    (line->state != DFTL_ACTIVE && owners) ||
		    (line->state == DFTL_FREE && line->used) ||
		    ((line->state == DFTL_FULL || line->state == DFTL_VICTIM) &&
		     line->used != sp->pgs_per_line))
			return dftl_bad(ftl);
		if (line->state == DFTL_VICTIM) {
			pqueue_t *q = ftl->pool[line->kind].victim;

			if (!line->pos || line->pos >= q->size || q->d[line->pos] != line)
				return dftl_bad(ftl);
		} else if (line->pos) {
			return dftl_bad(ftl);
		}
		for (ch = 0; ch < sp->nchs; ch++) {
			for (lun = 0; lun < sp->luns_per_ch; lun++) {
				struct ppa p = { .ppa = 0 };
				struct nand_block *blk;
				u32 bv = 0, bi = 0;

				p.g.blk = i;
				p.g.ch = ch;
				p.g.lun = lun;
				blk = get_blk(ftl->ssd, &p);
				for (pg = 0; pg < sp->pgs_per_blk; pg++) {
					u64 offset = ((pg / ftl->group_pages) * sp->tt_luns +
						      lun * sp->nchs + ch) * ftl->group_pages +
						     pg % ftl->group_pages;
					int status = blk->pg[pg].status;
					struct ppa mapped;

					p.g.pg = pg;
					if (status < PG_FREE || status > PG_VALID ||
					    ((offset < line->used) == (status == PG_FREE)))
						return dftl_bad(ftl);
					bv += status == PG_VALID;
					bi += status == PG_INVALID;
					lpn = ftl->rmap[dftl_ppa2pgidx(ftl, p)];
					if (status == PG_VALID && line->kind == DFTL_DATA) {
						if (lpn >= ftl->logical_pages)
							return dftl_bad(ftl);
						err = dftl_verify_lookup(ftl, lpn, &mapped);
						if (err || mapped.ppa != p.ppa)
							return dftl_bad(ftl);
					} else if (lpn != INVALID_LPN) {
						return dftl_bad(ftl);
					}
					if (line->kind == DFTL_TRANS && !(pg % ftl->group_pages)) {
						struct ppa iter = p;
						u32 j;

						for (j = 0; j < ftl->group_pages; j++, iter.g.pg++)
							if (get_pg(ftl->ssd, &iter)->status != status)
								return dftl_bad(ftl);
						if (status == PG_VALID) {
							err = dftl_tp_slot(ftl, p, &slot);
							if (err)
								return err;
							tpn = ftl->meta_oob[slot / ftl->group_pages];
							if (tpn >= ftl->n_tpages || ftl->gtd[tpn].flash_ppa.ppa != p.ppa)
								return dftl_bad(ftl);
						}
					}
				}
				if (bv != blk->vpc || bi != blk->ipc)
					return dftl_bad(ftl);
				vpc += bv;
				ipc += bi;
			}
		}
		if (vpc != line->vpc || ipc != line->ipc || vpc + ipc != line->used ||
		    (line->state == DFTL_FULL && ipc))
			return dftl_bad(ftl);
	}
	for (k = 0; k < DFTL_NR_KINDS; k++) {
		struct dftl_pool *pool = &ftl->pool[k];
		struct dftl_line *line;
		u32 count = 0;

		if (states[k][DFTL_FREE] != pool->n_free ||
		    states[k][DFTL_FULL] != pool->n_full ||
		    states[k][DFTL_VICTIM] != pool->n_victim ||
		    pool->n_victim != pqueue_size(pool->victim) ||
		    !pqueue_is_valid(pool->victim))
			return dftl_bad(ftl);
		list_for_each_entry(line, &pool->free, entry)
			if (++count > pool->n_free || line->state != DFTL_FREE || line->kind != k)
				return dftl_bad(ftl);
		if (count != pool->n_free)
			return dftl_bad(ftl);
		count = 0;
		list_for_each_entry(line, &pool->full, entry)
			if (++count > pool->n_full || line->state != DFTL_FULL || line->kind != k)
				return dftl_bad(ftl);
		if (count != pool->n_full)
			return dftl_bad(ftl);
	}
	for (k = 0; k < 2; k++) {
		struct dftl_pending_group *pending = &ftl->pending[k];
		struct dftl_wp *wp = &ftl->wp[k];

		if (pending->used >= ftl->group_pages ||
		    pending->charged_bytes != (k == DFTL_DATA_USER ? pending->used * sp->pgsz : 0) ||
		    (wp->line && wp->next % ftl->group_pages != pending->used))
			return dftl_bad(ftl);
		if (pending->used) {
			struct ppa first;

			if (!wp->line || wp->next < pending->used)
				return dftl_bad(ftl);
			first = dftl_line_ppa(ftl, wp->line->id, wp->next - pending->used);
			if (first.ppa != pending->first.ppa)
				return dftl_bad(ftl);
		}
	}
	return 0;
}

static int dftl_drain_part(struct dftl_ftl *ftl, struct dftl_io_ctx *ctx)
{
	u32 i;
	int err = dftl_seal_data_group(ftl, DFTL_DATA_USER, ctx);

	if (err)
		return err;
	ctx->blocking_ns = max(ctx->blocking_ns, ctx->ready_ns);
	for (i = 0; i < ftl->cmt_capacity; i++) {
		err = dftl_writeback_tp(ftl, &ftl->frames[i], DFTL_TP_FLUSH, ctx);
		if (err)
			return err;
	}
	ctx->ready_ns = max(ctx->ready_ns, ssd_next_idle_time(ftl->ssd));
	ctx->blocking_ns = max(ctx->blocking_ns, ctx->ready_ns);
	ctx->latest_ns = max(ctx->latest_ns, ctx->ready_ns);
	ftl->state_ready_ns = max(ftl->state_ready_ns, ctx->ready_ns);
	if (DFTL_VERIFY_ON_FLUSH)
		return dftl_verify_mapping(ftl);
	return 0;
}

static int dftl_write_one(struct dftl_ftl *ftl, u64 lpn, struct dftl_io_ctx *ctx)
{
	struct dftl_cmt_page *f;
	struct ppa old, p;
	int err = dftl_cmt_get(ftl, lpn / ftl->entries_per_tp, &f, ctx);

	if (err)
		return err;
	f->pins++;
	/* CMT eviction has already sealed any pending group. GC may now patch f. */
	err = dftl_ensure_space(ftl, DFTL_DATA, ctx);
	if (err)
		goto out;
	err = dftl_map_get(ftl, f->entries, lpn % ftl->entries_per_tp, &old);
	if (err)
		goto out;
	if (old.ppa != UNMAPPED_PPA &&
	    (!dftl_valid_ppa(ftl, old, DFTL_DATA) ||
	     get_pg(ftl->ssd, &old)->status != PG_VALID ||
	     ftl->rmap[dftl_ppa2pgidx(ftl, old)] != lpn)) {
		err = dftl_bad(ftl);
		goto out;
	}
	err = dftl_append_data(ftl, DFTL_DATA_USER, lpn, &p, ctx);
	if (err)
		goto out;
	err = dftl_map_set(ftl, f->entries, lpn % ftl->entries_per_tp, p);
	if (err)
		goto out;
	f->dirty = true;
	if (old.ppa != UNMAPPED_PPA) {
		err = dftl_mark_page(ftl, old, PG_INVALID);
		if (err)
			goto out;
		ftl->rmap[dftl_ppa2pgidx(ftl, old)] = INVALID_LPN;
	}
	if (ftl->pending[DFTL_DATA_USER].used == ftl->group_pages)
		err = dftl_seal_data_group(ftl, DFTL_DATA_USER, ctx);
out:
	f->pins--;
	return err;
}

static bool dftl_same_flashpg(struct dftl_ftl *ftl, struct ppa a, struct ppa b)
{
	return a.h.blk_in_ssd == b.h.blk_in_ssd &&
		a.g.pg / ftl->ssd->sp.pgs_per_flashpg == b.g.pg / ftl->ssd->sp.pgs_per_flashpg;
}

static void dftl_issue_read(struct dftl_ftl *ftl, struct ppa p, u32 bytes,
			    u64 ready, bool mapping_hit, struct dftl_io_ctx *ctx)
{
	if (!bytes)
		return;
	ctx->ready_ns = max(ctx->ready_ns, ready);
	dftl_nand(ftl, ctx, p, NAND_READ, bytes, false, true, true);
	ftl->stats.data_read_bytes += bytes;
	ctx->ret->read_hits.flash_data_reads++;
	ctx->ret->read_hits.flash_data_mapping_hits += mapping_hit;
}

static int dftl_read_part(struct dftl_ftl *ftl, u64 first, u64 end, u32 nr_parts,
			  struct dftl_io_ctx *ctx)
{
	struct ppa prev = { .ppa = UNMAPPED_PPA };
	u32 bytes = 0;
	u64 lpn, group_ready = ctx->ready_ns;
	bool group_mapping_hit = true;
	int err;

	for (lpn = first; lpn <= end; lpn += nr_parts) {
		u64 local = lpn / nr_parts;
		u64 tpn = local / ftl->entries_per_tp;
		u64 forward;
		bool pending, mapping_hit;
		struct dftl_cmt_page *f;
		struct ppa p;

		mapping_hit = ftl->gtd[tpn].cached != NULL;
		ctx->ret->read_hits.read_lpns++;
		err = dftl_cmt_get(ftl, tpn, &f, ctx);
		if (err)
			return err;
		err = dftl_map_get(ftl, f->entries, local % ftl->entries_per_tp, &p);
		if (err)
			return err;
		if (p.ppa == UNMAPPED_PPA)
			continue;
		if (!dftl_valid_ppa(ftl, p, DFTL_DATA) ||
		    get_pg(ftl->ssd, &p)->status != PG_VALID ||
		    ftl->rmap[dftl_ppa2pgidx(ftl, p)] != local)
			return dftl_bad(ftl);
		ctx->ret->read_hits.dram_hits += mapping_hit;
		pending = dftl_pending_ppa(ftl, p);
		forward = ssd_buffer_read_start(ftl->ssd, p, ctx->ready_ns,
						pending ? ftl->pending[DFTL_DATA_USER].ready_ns : 0);
		if (bytes && (forward || !dftl_same_flashpg(ftl, p, prev))) {
			dftl_issue_read(ftl, prev, bytes, group_ready, group_mapping_hit, ctx);
			bytes = 0;
			group_mapping_hit = true;
		}
		if (forward) {
			u64 done = ssd_advance_buffer_read(ftl->ssd, max(forward, ctx->ready_ns),
							   &ctx->ret->latency);

			ctx->ready_ns = done;
			ctx->blocking_ns = max(ctx->blocking_ns, done);
			ctx->latest_ns = max(ctx->latest_ns, done);
			continue;
		}
		if (pending) {
			/* Sealing keeps the PPA and advances ready_ns to program completion. */
			err = dftl_seal_data_group(ftl, DFTL_DATA_USER, ctx);
			if (err)
				return err;
		}
		if (!bytes)
			prev = p;
		bytes += ftl->ssd->sp.pgsz;
		group_mapping_hit &= mapping_hit;
		group_ready = max(group_ready, ctx->ready_ns);
	}
	dftl_issue_read(ftl, prev, bytes, group_ready, group_mapping_hit, ctx);
	return 0;
}

static u64 dftl_host_part_bytes(u64 first, u64 end, u32 parts, u64 slba, u64 nlb,
			       const struct ssdparams *sp)
{
	u64 lpn, sectors = 0;

	for (lpn = first; lpn <= end; lpn += parts)
		sectors += min(slba + nlb, (lpn + 1) * sp->secs_per_pg) -
			   max(slba, lpn * sp->secs_per_pg);
	return LBA_TO_BYTE(sectors);
}

bool nvmev_demand_proc_io(struct nvmev_ns *ns, struct nvmev_request *req,
				struct nvmev_result *ret)
{
	struct dftl_ftl *ftls = ns->ftls;
	struct ssdparams *sp = &ftls[0].ssd->sp;
	struct buffer *wbuf = ftls[0].ssd->write_buffer;
	struct nvme_command *cmd = req->cmd;
	u8 opcode = cmd->common.opcode;
	bool write = opcode == nvme_cmd_write;
	bool flush = opcode == nvme_cmd_flush;
	u64 slba = 0, nlb = 0, start = 0, end = 0, xfer_done = req->nsecs_start;
	struct dftl_io_ctx ctx = {
		.req = req, .ret = ret, .ready_ns = req->nsecs_start,
		.blocking_ns = req->nsecs_start, .latest_ns = req->nsecs_start,
	};
	u32 i;
	int err = 0;
	bool drain;

	if (!flush && !write && opcode != nvme_cmd_read) {
		ret->status = NVME_SC_INVALID_OPCODE;
		return true;
	}
	for (i = 0; i < ns->nr_parts; i++) {
		if (ftls[i].faulted) {
			ret->status = NVME_SC_INTERNAL;
			return true;
		}
	}
	if (!flush) {
		u64 capacity = BYTE_TO_LBA(ns->size);

		slba = le64_to_cpu(cmd->rw.slba);
		nlb = (u64)le16_to_cpu(cmd->rw.length) + 1;
		if (slba >= capacity || nlb > capacity - slba) {
			ret->status = NVME_SC_LBA_RANGE;
			return true;
		}
		if (LBA_TO_BYTE(nlb) > (PAGE_SIZE << MDTS)) {
			ret->status = NVME_SC_INVALID_FIELD;
			return true;
		}
		start = slba / sp->secs_per_pg;
		end = (slba + nlb - 1) / sp->secs_per_pg;
	}
	if (write) {
		u32 needed = (end - start + 1) * sp->pgsz;

		/* No state or statistics have changed if admission asks for a retry. */
		if (buffer_allocate(wbuf, needed) != needed)
			return false;
		ctx.unused_reserved_buffer_bytes = needed;
		xfer_done = ssd_advance_write_buffer(ftls[0].ssd, req->nsecs_start,
						     LBA_TO_BYTE(nlb), &ret->latency);
		ctx.blocking_ns = xfer_done;
	}
	drain = flush || (write && ((le16_to_cpu(cmd->rw.control) & NVME_RW_FUA) ||
				   !sp->write_early_completion));
	if (!write && !flush) {
		u64 fw = LBA_TO_BYTE(nlb) <= (u64)sp->pgsz * ns->nr_parts ?
			sp->fw_4kb_rd_lat : sp->fw_rd_lat;

		nvmev_latency_span(&ret->latency, LAT_FIRMWARE, req->nsecs_start,
				   req->nsecs_start + fw);
	}
	for (i = 0; i < ns->nr_parts; i++) {
		struct dftl_ftl *ftl = &ftls[i];
		u64 first = start + (i + ns->nr_parts - start % ns->nr_parts) % ns->nr_parts;
		u64 lpn;

		if (!flush && first > end)
			continue;
		ctx.ready_ns = max(xfer_done, ftl->state_ready_ns);
		if (!write && !flush)
			ctx.ready_ns += LBA_TO_BYTE(nlb) <= (u64)sp->pgsz * ns->nr_parts ?
				sp->fw_4kb_rd_lat : sp->fw_rd_lat;
		ctx.blocking_ns = max(ctx.blocking_ns, ctx.ready_ns);
		if (write) {
			ftl->stats.host_write_bytes +=
				dftl_host_part_bytes(first, end, ns->nr_parts, slba, nlb, sp);
			for (lpn = first; lpn <= end; lpn += ns->nr_parts) {
				err = dftl_write_one(ftl, lpn / ns->nr_parts, &ctx);
				if (err)
					break;
			}
		} else if (!flush) {
			ftl->stats.host_read_bytes +=
				dftl_host_part_bytes(first, end, ns->nr_parts, slba, nlb, sp);
			err = dftl_read_part(ftl, first, end, ns->nr_parts, &ctx);
		}
		if (!err && drain)
			err = dftl_drain_part(ftl, &ctx);
		if (flush)
			ftl->stats.flushes++;
		ftl->state_ready_ns = max(ftl->state_ready_ns, ctx.ready_ns);
		ctx.latest_ns = max(ctx.latest_ns, ctx.ready_ns);
		if (err)
			break;
	}
	/* Release untouched admission reservations even on an error completion. */
	if (ctx.unused_reserved_buffer_bytes)
		buffer_release(wbuf, ctx.unused_reserved_buffer_bytes);
	if (ctx.release_bytes)
		schedule_internal_operation(req->sq_id, ctx.release_done_ns, wbuf, ctx.release_bytes);
	if (err) {
		/* Never retry a partially accepted command or erase an uncommitted source. */
		for (i = 0; i < ns->nr_parts; i++)
			ftls[i].faulted = true;
		ret->status = NVME_SC_INTERNAL;
	} else {
		ret->status = NVME_SC_SUCCESS;
	}
	ret->nsecs_target = max(req->nsecs_start, drain || err ? ctx.latest_ns : ctx.blocking_ns);
	if (flush)
		nvmev_latency_span(&ret->latency, LAT_FLUSH_WAIT, req->nsecs_start, ret->nsecs_target);
	return true;
}

static int dftl_init_namespace(struct nvmev_ns *ns,
			       const struct nvmev_ftl_init_args *args)
{
	return nvmev_demand_init_namespace(ns, args, NULL);
}

const struct nvmev_ftl_ops nvmev_dftl_ops = {
	.name = "dftl",
	.init_namespace = dftl_init_namespace,
	.remove_namespace = nvmev_demand_remove_namespace,
	.proc_io_cmd = nvmev_demand_proc_io,
	.max_internal_ops = 1,
};
