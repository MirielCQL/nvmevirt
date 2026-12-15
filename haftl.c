// SPDX-License-Identifier: GPL-2.0-only
/* HAFTL uses the LeaFTL I/O engine with per-LPN PLR constraints. */
#ifdef LEAFTL_USER_TEST
#include "tests/leaftl_shim.h"
#else
#include <linux/overflow.h>
#include <linux/sort.h>
#include <linux/vmalloc.h>
#include "nvmev.h"
#endif
#include "haftl.h"

#define HAFTL_HOT_GAMMA 1
#define HAFTL_COLD_GAMMA 16
#define HAFTL_READS_PER_WINDOW 100000U
#define HAFTL_MAX_READ_TARGETS (ONESHOT_PAGE_SIZE / 4096)
#define HAFTL_INVALID_SEGMENT_THRESHOLD 20U
#define HAFTL_TOTAL_SEGMENT_THRESHOLD 128U

enum haftl_read_count {
	HAFTL_UNTOUCHED,
	HAFTL_READ_ONCE,
	HAFTL_READ_MULTIPLE,
	HAFTL_TOUCHED_ZERO, /* A program cleared the count. Keep the list entry. */
};

struct haftl_lpn_list {
	void *lpns;
	size_t count;
};

/* One table and one NAND read window per namespace, owned by the dispatcher. */
struct haftl_namespace {
	struct lea_cache cache;
	struct haftl_lpn_list touched, hot;
	u8 *counts, *hot_bits;
	u32 window_reads;
	bool wide_indices;
};

struct haftl_read_targets {
	u64 lpns[HAFTL_MAX_READ_TARGETS]; /* Partition-local, validated by the caller. */
	u32 count;
};

static struct haftl_namespace *haftl_namespace(const struct lea_ftl *ftl)
{
	return container_of(ftl->cache, struct haftl_namespace, cache);
}

static u64 haftl_global_lpn(const struct lea_ftl *ftl, u64 local)
{
	/* The partition sizes split the namespace by quotient and remainder.
	 * A valid local LPN therefore maps to an index below the namespace size.
	 */
	return local * SSD_PARTITIONS + ftl->partition_id;
}

static int haftl_init_heat(struct haftl_namespace *state, u64 lpns, u32 max_targets)
{
	u64 samples = (u64)HAFTL_READS_PER_WINDOW * max_targets;
	/* Each touched LPN needs one sample and each hot LPN needs at least two. */
	u64 touched = min(lpns, samples), hot = min(lpns, samples / 2);
	u64 counter_bytes = DIV_ROUND_UP_ULL(lpns, 4);
	u64 hot_bytes = DIV_ROUND_UP_ULL(lpns, 8);
	size_t index_bytes;

	state->wide_indices = lpns > (u64)U32_MAX + 1;
	index_bytes = state->wide_indices ? sizeof(u64) : sizeof(u32);
	if (counter_bytes > SIZE_MAX || hot_bytes > SIZE_MAX ||
	    touched > SIZE_MAX / index_bytes || hot > SIZE_MAX / index_bytes)
		return -EOVERFLOW;
	state->counts = kvzalloc(counter_bytes, GFP_KERNEL);
	state->hot_bits = kvzalloc(hot_bytes, GFP_KERNEL);
	state->touched.lpns = kvmalloc_array(touched, index_bytes, GFP_KERNEL);
	state->hot.lpns = kvmalloc_array(hot, index_bytes, GFP_KERNEL);
	if (!state->counts || !state->hot_bits || !state->touched.lpns || !state->hot.lpns)
		return -ENOMEM;
	return 0;
}

static u64 haftl_list_lpn(const struct haftl_namespace *state,
			 const struct haftl_lpn_list *list, size_t index)
{
	return state->wide_indices ? ((u64 *)list->lpns)[index] : ((u32 *)list->lpns)[index];
}

static void haftl_list_append(const struct haftl_namespace *state, struct haftl_lpn_list *list,
			      u64 lpn)
{
	if (state->wide_indices)
		((u64 *)list->lpns)[list->count] = lpn;
	else
		((u32 *)list->lpns)[list->count] = lpn;
	list->count++;
}

static enum haftl_read_count haftl_count(const struct haftl_namespace *state, u64 lpn)
{
	return (state->counts[lpn / 4] >> (2 * (lpn % 4))) & 3;
}

static void haftl_set_count(struct haftl_namespace *state, u64 lpn, enum haftl_read_count count)
{
	u32 shift = 2 * (lpn % 4);
	u8 *byte = &state->counts[lpn / 4];

	*byte = (*byte & ~(3U << shift)) | (count << shift);
}

static void haftl_close_window(struct haftl_namespace *state)
{
	size_t i;

	for (i = 0; i < state->hot.count; i++) {
		u64 lpn = haftl_list_lpn(state, &state->hot, i);

		state->hot_bits[lpn / 8] &= ~BIT(lpn % 8);
	}
	state->hot.count = 0;
	for (i = 0; i < state->touched.count; i++) {
		u64 lpn = haftl_list_lpn(state, &state->touched, i);

		if (haftl_count(state, lpn) == HAFTL_READ_MULTIPLE) {
			state->hot_bits[lpn / 8] |= BIT(lpn % 8);
			haftl_list_append(state, &state->hot, lpn);
		}
		haftl_set_count(state, lpn, HAFTL_UNTOUCHED);
	}
	state->touched.count = 0;
	state->window_reads = 0;
}

static void haftl_record_read(struct lea_ftl *ftl, const struct haftl_read_targets *targets)
{
	struct haftl_namespace *state = haftl_namespace(ftl);
	u32 i;

	for (i = 0; targets && i < targets->count; i++) {
		u64 lpn = haftl_global_lpn(ftl, targets->lpns[i]);
		enum haftl_read_count count = haftl_count(state, lpn);

		if (count == HAFTL_UNTOUCHED)
			haftl_list_append(state, &state->touched, lpn);
		if (count != HAFTL_READ_MULTIPLE)
			haftl_set_count(state, lpn, count == HAFTL_READ_ONCE ?
					HAFTL_READ_MULTIPLE : HAFTL_READ_ONCE);
	}
	if (++state->window_reads == HAFTL_READS_PER_WINDOW)
		haftl_close_window(state);
}

static void haftl_cool_lpn(struct lea_ftl *ftl, u64 local)
{
	struct haftl_namespace *state = haftl_namespace(ftl);
	u64 lpn = haftl_global_lpn(ftl, local);

	state->hot_bits[lpn / 8] &= ~BIT(lpn % 8);
	if (haftl_count(state, lpn) != HAFTL_UNTOUCHED)
		haftl_set_count(state, lpn, HAFTL_TOUCHED_ZERO);
}

static s64 haftl_gamma(const struct lea_ftl *ftl, u64 local)
{
	const struct haftl_namespace *state = haftl_namespace(ftl);
	u64 lpn = haftl_global_lpn(ftl, local);

	return state->hot_bits[lpn / 8] & BIT(lpn % 8) ? HAFTL_HOT_GAMMA : HAFTL_COLD_GAMMA;
}

struct lea_mapping_update {
	u32 offset;
	struct ppa ppa;
};

static int lea_data_gc(struct lea_ftl *ftl, struct lea_io_ctx *ctx);
static int lea_compact(struct lea_group *g, const struct lea_mapping_update *update);

static int lea_bad(struct lea_ftl *ftl)
{
	ftl->faulted = true;
	return -EUCLEAN;
}

static bool lea_valid_ppa(struct lea_ftl *ftl, struct ppa p, enum lea_kind kind)
{
	struct ssdparams *sp = &ftl->ssd->sp;

	return p.ppa != UNMAPPED_PPA && !p.g.rsv && !p.g.pl &&
		p.g.ch < sp->nchs && p.g.lun < sp->luns_per_ch &&
		p.g.blk < sp->blks_per_pl && p.g.pg < sp->pgs_per_blk;
}

static u64 lea_ppa2pgidx(struct lea_ftl *ftl, struct ppa p)
{
	struct ssdparams *sp = &ftl->ssd->sp;

	return p.g.ch * sp->pgs_per_ch + p.g.lun * sp->pgs_per_lun +
		p.g.blk * sp->pgs_per_blk + p.g.pg;
}

static struct ppa lea_line_ppa(struct lea_ftl *ftl, u32 line, u32 offset)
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

static int lea_cmp_pri(pqueue_pri_t next, pqueue_pri_t curr)
{
	return next > curr;
}

static pqueue_pri_t lea_get_pri(void *p) { return ((struct lea_line *)p)->vpc; }

static void lea_set_pri(void *p, pqueue_pri_t v) { ((struct lea_line *)p)->vpc = v; }

static size_t lea_get_pos(void *p) { return ((struct lea_line *)p)->pos; }

static void lea_set_pos(void *p, size_t v) { ((struct lea_line *)p)->pos = v; }

static int lea_enqueue_victim(struct lea_ftl *ftl, struct lea_line *line)
{
	struct lea_pool *pool = &ftl->pool[line->kind];

	/* The queue is preallocated for every line in this pool. Never grow it. */
	if (pool->victim->size >= pool->victim->avail)
		return lea_bad(ftl);
	line->state = LEA_VICTIM;
	if (pqueue_insert(pool->victim, line))
		return lea_bad(ftl);
	pool->n_victim++;
	return 0;
}

static int lea_mark_page(struct lea_ftl *ftl, struct ppa p, int status)
{
	struct lea_line *line;
	struct lea_pool *pool;
	struct nand_block *blk;
	struct nand_page *pg;
	enum lea_kind kind = LEA_DATA;

	if (!lea_valid_ppa(ftl, p, kind))
		return lea_bad(ftl);
	line = &ftl->lines[p.g.blk];
	pool = &ftl->pool[kind];
	blk = get_blk(ftl->ssd, &p);
	pg = get_pg(ftl->ssd, &p);
	if (status == PG_VALID) {
		if (pg->status != PG_FREE || line->state != LEA_ACTIVE)
			return lea_bad(ftl);
		blk->vpc++;
		line->vpc++;
	} else if (status == PG_INVALID) {
		if (pg->status == PG_VALID) {
			if (!blk->vpc || !line->vpc)
				return lea_bad(ftl);
			blk->vpc--;
			if (line->state == LEA_VICTIM)
				pqueue_change_priority(pool->victim, line->vpc - 1, line);
			else
				line->vpc--;
		} else if (pg->status != PG_FREE || line->state != LEA_ACTIVE) {
			return lea_bad(ftl);
		}
		blk->ipc++;
		line->ipc++;
	} else {
		return lea_bad(ftl);
	}
	pg->status = status;
	if (line->state == LEA_FULL && line->ipc) {
		list_del_init(&line->entry);
		pool->n_full--;
		return lea_enqueue_victim(ftl, line);
	}
	return 0;
}

static int lea_prepare_wp(struct lea_ftl *ftl, enum lea_path path)
{
	struct lea_wp *wp = &ftl->wp[path];
	enum lea_kind kind = LEA_DATA;
	struct lea_pool *pool = &ftl->pool[kind];
	bool gc = path == LEA_DATA_GC;
	struct lea_line *line;

	if (wp->line)
		return 0;
	if (pool->n_free <= (gc ? 1 : ftl->low_free))
		return -ENOSPC;
	line = list_first_entry_or_null(&pool->free, struct lea_line, entry);
	if (!line || line->state != LEA_FREE || line->used || line->vpc || line->ipc)
		return lea_bad(ftl);
	list_del_init(&line->entry);
	pool->n_free--;
	line->state = LEA_ACTIVE;
	wp->line = line;
	wp->next = 0;
	return 0;
}

static int lea_advance_wp(struct lea_ftl *ftl, enum lea_path path)
{
	struct lea_wp *wp = &ftl->wp[path];
	struct lea_line *line = wp->line;
	struct lea_pool *pool;

	if (!line || line->state != LEA_ACTIVE || wp->next != line->used)
		return lea_bad(ftl);
	wp->next++;
	line->used++;
	if (wp->next < ftl->ssd->sp.pgs_per_line)
		return 0;
	if (line->vpc + line->ipc != line->used)
		return lea_bad(ftl);
	wp->line = NULL; /* Allocate the next line lazily, after a space check. */
	wp->next = 0;
	if (line->ipc)
		return lea_enqueue_victim(ftl, line);
	pool = &ftl->pool[line->kind];
	line->state = LEA_FULL;
	list_add_tail(&line->entry, &pool->full);
	pool->n_full++;
	return 0;
}

static struct lea_unit_timing *lea_unit(struct lea_ftl *ftl, struct ppa p)
{
	return &ftl->unit_timing[div_u64(lea_ppa2pgidx(ftl, p), ftl->group_pages)];
}

/* Join an actual dependency, not every NAND command that happens to be issued. */
static void lea_wait_for(struct lea_io_ctx *ctx, u64 done)
{
	ctx->ready_ns = max(ctx->ready_ns, done);
	ctx->blocking_ns = max(ctx->blocking_ns, done);
	ctx->latest_ns = max(ctx->latest_ns, done);
}

static u64 lea_nand(struct lea_ftl *ftl, struct lea_io_ctx *ctx, struct ppa p,
		    int cmd, u64 bytes, bool gc, bool blocking, bool pcie, u64 issue_ns)
{
	struct lea_unit_timing *unit = lea_unit(ftl, p);
	struct nand_cmd ncmd = {
		.type = gc ? GC_IO : USER_IO,
		.cmd = cmd,
		.xfer_size = bytes,
		.stime = max_t(u64, 1, issue_ns),
		.interleave_pci_dma = pcie,
		.ppa = &p,
		.latency = &ctx->ret->latency,
	};
	u64 done;

	/* A read must see its own program; a reused unit must see its erase.
	 * Same-LUN/channel contention remains owned by ssd_advance_nand(). */
	if (cmd != NAND_ERASE)
		ncmd.stime = max(ncmd.stime, unit->ready_ns);
	if (cmd == NAND_WRITE)
		ncmd.stime = max(ncmd.stime, unit->read_done_ns);
	done = ssd_advance_nand(ftl->ssd, &ncmd);
	if (cmd == NAND_WRITE)
		unit->ready_ns = done;
	else if (cmd == NAND_READ)
		unit->read_done_ns = max(unit->read_done_ns, done);
	ctx->latest_ns = max(ctx->latest_ns, done);
	ftl->nand_latest_ns = max(ftl->nand_latest_ns, done);
	if (ftl->data_gc_running)
		ftl->gc_done_ns = max(ftl->gc_done_ns, done);
	if (blocking)
		ctx->blocking_ns = max(ctx->blocking_ns, done);
	return done;
}

/* Data and mapping-page reads advance the window. OOB probes use lea_nand directly. */
static u64 haftl_read_nand(struct lea_ftl *ftl, struct lea_io_ctx *ctx, struct ppa p,
			   u64 bytes, bool gc, bool blocking, bool pcie, u64 issue_ns,
			   const struct haftl_read_targets *targets)
{
	u64 done = lea_nand(ftl, ctx, p, NAND_READ, bytes, gc, blocking, pcie, issue_ns);

	if (p.ppa != UNMAPPED_PPA)
		haftl_record_read(ftl, targets);
	return done;
}

static u64 lea_free_slots(struct lea_ftl *ftl, enum lea_kind kind)
{
	u32 first = LEA_DATA_USER;
	u64 slots = (u64)ftl->pool[kind].n_free * ftl->ssd->sp.pgs_per_line;
	u32 i;

	for (i = first; i < first + 2; i++)
		if (ftl->wp[i].line)
			slots += ftl->ssd->sp.pgs_per_line - ftl->wp[i].next;
	return slots;
}

static int lea_ensure_space(struct lea_ftl *ftl, enum lea_kind kind,
			     struct lea_io_ctx *ctx)
{
	u32 path = LEA_DATA_USER;
	u64 limit = (u64)ftl->pool[kind].n_lines *
		(ftl->ssd->sp.pgs_per_line / ftl->group_pages) + 1;
	int err;

	if (ftl->wp[path].line)
		return 0;
	while (ftl->pool[kind].n_free <= ftl->low_free) {
		if (!limit--)
			return -ENOSPC;
		err = lea_data_gc(ftl, ctx);
		if (err)
			return err;
	}
	return lea_prepare_wp(ftl, path);
}

struct lea_sort_page {
	u64 lpn, old_ppn;
	struct lea_segment *segment;
	struct ppa *exact;
};

static bool lea_member(const struct lea_segment *s, u32 x)
{
	return x >= s->start && x - s->start <= s->span &&
		(s->members[(x - s->start) / 64] & BIT_ULL((x - s->start) % 64));
}

static struct lea_segment *lea_base_segment(struct lea_group *g, u32 x)
{
	struct lea_segment *base = g->base;
	u32 lo = 0, hi = g->base_count;

	while (lo < hi) {
		u32 mid = lo + (hi - lo) / 2;

		if (base[mid].start <= x)
			lo = mid + 1;
		else
			hi = mid;
	}
	return lo && lea_member(&base[lo - 1], x) ? &base[lo - 1] : NULL;
}

/* Buffered pages can move when their unit is programmed. Both the update log
 * and a rebuilt base keep such mappings as individually patchable points.
 */
static bool lea_pending_record(struct lea_ftl *ftl, struct lea_sort_page *page)
{
	struct lea_group *g = &ftl->groups[page->lpn / ftl->entries_per_tp];
	u32 x = page->lpn % ftl->entries_per_tp, i;
	struct lea_segment *s = NULL;

	if (!g->resident || !g->dirty)
		return false;
	for (i = g->nr_updates; i; i--) {
		if (g->updates[i - 1].start == x) {
			s = &g->updates[i - 1];
			break;
		}
	}
	if (!s && g->raw) {
		struct ppa *entry = &((struct ppa *)g->base)[x];

		if (entry->ppa == UNMAPPED_PPA || lea_ppa2pgidx(ftl, *entry) != page->old_ppn)
			return false;
		page->exact = entry;
		return true;
	}
	if (!s)
		s = lea_base_segment(g, x);
	if (!s || s->gamma || s->span || s->origin != page->old_ppn)
		return false;
	page->segment = s;
	return true;
}

static int lea_sort_pending_user(struct lea_ftl *ftl, const struct lea_pending_group *pending)
{
	struct lea_sort_page pages[ONESHOT_PAGE_SIZE / 4096];
	u32 slots[ARRAY_SIZE(pages)], nr = 0, i;
	struct ppa p = pending->first;
	u64 first_ppn = lea_ppa2pgidx(ftl, p);

	if (pending->used > ARRAY_SIZE(pages))
		return lea_bad(ftl);
	for (i = 0; i < pending->used; i++, p.g.pg++) {
		u64 ppn = first_ppn + i, lpn;
		u32 j;

		if (get_pg(ftl->ssd, &p)->status != PG_VALID)
			continue;
		lpn = ftl->rmap[ppn];
		if (lpn >= ftl->logical_pages)
			return lea_bad(ftl);
		/* Sort LPNs while retaining the valid physical slots in PPN order. */
		slots[nr] = i;
		for (j = nr; j && pages[j - 1].lpn > lpn; j--)
			pages[j] = pages[j - 1];
		if (j && pages[j - 1].lpn == lpn)
			return lea_bad(ftl);
		pages[j] = (struct lea_sort_page){ .lpn = lpn, .old_ppn = ppn };
		nr++;
	}
	/* Resolve every changed L2P entry before modifying either direction. */
	for (i = 0; i < nr; i++) {
		struct lea_sort_page *page = &pages[i];

		if (page->old_ppn != first_ppn + slots[i] && !lea_pending_record(ftl, page))
			return lea_bad(ftl);
	}
	for (i = 0; i < nr; i++) {
		struct lea_sort_page *page = &pages[i];
		u64 ppn = first_ppn + slots[i];

		if (page->old_ppn == ppn)
			continue;
		if (page->segment) {
			page->segment->origin = ppn;
		} else {
			*page->exact = pending->first;
			page->exact->g.pg += slots[i];
		}
		ftl->rmap[ppn] = page->lpn;
	}
	return 0;
}

static int lea_seal_data_group(struct lea_ftl *ftl, enum lea_path path,
			       struct lea_io_ctx *ctx)
{
	struct lea_pending_group *pending;
	const struct lea_gc_delta *gc_deltas = NULL;
	struct ppa iter;
	bool gc = path == LEA_DATA_GC;
	u32 i, nr_data_pages;
	int err;
	u64 done;

	if (path != LEA_DATA_USER && path != LEA_DATA_GC)
		return lea_bad(ftl);
	pending = &ftl->pending[path];
	if (!pending->used)
		return 0;
	nr_data_pages = pending->used;
	if (gc) {
		/* The pending unit is the tail of the unpublished GC deltas. */
		if (nr_data_pages > ftl->nr_deltas)
			return lea_bad(ftl);
		gc_deltas = &ftl->deltas[ftl->nr_deltas - nr_data_pages];
		iter = pending->first;
		for (i = 0; i < nr_data_pages; i++, iter.g.pg++) {
			if (gc_deltas[i].new_ppa.ppa != iter.ppa ||
			    gc_deltas[i].lpn >= ftl->logical_pages ||
			    get_pg(ftl->ssd, &iter)->status != PG_VALID)
				return lea_bad(ftl);
		}
	}
	while (pending->used < ftl->group_pages) {
		struct lea_wp *wp = &ftl->wp[path];
		struct ppa pad;

		if (!wp->line)
			return lea_bad(ftl);
		pad = lea_line_ppa(ftl, wp->line->id, wp->next);
		err = lea_mark_page(ftl, pad, PG_INVALID);
		if (err)
			return err;
		pending->used++;
		ftl->stats.padding_bytes += ftl->ssd->sp.pgsz;
		if (!gc)
			ftl->ssd->data_padding_bytes += ftl->ssd->sp.pgsz;
		err = lea_advance_wp(ftl, path);
		if (err)
			return err;
	}
	if (!gc) {
		err = lea_sort_pending_user(ftl, pending);
		if (err)
			return err;
	}
	done = lea_nand(ftl, ctx, pending->first, NAND_WRITE, ftl->tp_bytes, gc, false, false,
			max(ctx->ready_ns, pending->ready_ns));
	if (gc)
		for (i = 0; i < nr_data_pages; i++)
			haftl_cool_lpn(ftl, gc_deltas[i].lpn);
	/* GC destinations are unpublished (INVALID_LPN) until delta commit.
	 * Host destinations already have a Group whose writeback must wait. */
	iter = pending->first;
	for (i = 0; !gc && i < nr_data_pages; i++, iter.g.pg++) {
		u64 lpn = ftl->rmap[lea_ppa2pgidx(ftl, iter)];

		if (get_pg(ftl->ssd, &iter)->status == PG_VALID && lpn < ftl->logical_pages) {
			struct lea_group *g = &ftl->groups[lpn / ftl->entries_per_tp];

			haftl_cool_lpn(ftl, lpn);
			g->data_ready_ns = max(g->data_ready_ns, done);
		}
	}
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

static int lea_append_data(struct lea_ftl *ftl, enum lea_path path, u64 lpn,
			    struct ppa *p, struct lea_io_ctx *ctx, u64 data_ready_ns)
{
	struct lea_wp *wp = &ftl->wp[path];
	struct lea_pending_group *pending = &ftl->pending[path];
	int err;

	if (!wp->line || pending->used >= ftl->group_pages || lpn >= ftl->logical_pages)
		return lea_bad(ftl);
	if (path == LEA_DATA_USER && ctx->unused_reserved_buffer_bytes < ftl->ssd->sp.pgsz)
		return lea_bad(ftl);
	*p = lea_line_ppa(ftl, wp->line->id, wp->next);
	if (!pending->used) {
		if (p->g.pg % ftl->group_pages)
			return lea_bad(ftl);
		pending->first = *p;
	}
	err = lea_mark_page(ftl, *p, PG_VALID);
	if (err)
		return err;
	ftl->rmap[lea_ppa2pgidx(ftl, *p)] = path == LEA_DATA_GC ? INVALID_LPN : lpn;
	pending->used++;
	pending->ready_ns = max(pending->ready_ns, data_ready_ns);
	if (path == LEA_DATA_USER) {
		pending->charged_bytes += ftl->ssd->sp.pgsz;
		ctx->unused_reserved_buffer_bytes -= ftl->ssd->sp.pgsz;
	}
	return lea_advance_wp(ftl, path);
}

static bool lea_pending_ppa(struct lea_ftl *ftl, struct ppa p)
{
	struct lea_pending_group *pending = &ftl->pending[LEA_DATA_USER];
	struct ppa base = p;

	base.g.pg -= p.g.pg % ftl->group_pages;
	return pending->used && base.ppa == pending->first.ppa;
}

static int lea_gc_victim(struct lea_ftl *ftl, enum lea_kind kind,
			  struct lea_line **result)
{
	struct lea_pool *pool = &ftl->pool[kind];
	struct lea_line *line = pqueue_peek(pool->victim);
	u64 available, needed;
	u32 gc_path = LEA_DATA_GC;
	struct lea_wp *wp = &ftl->wp[gc_path];

	if (!line || line->vpc > ftl->ssd->sp.pgs_per_line - ftl->group_pages)
		return -ENOSPC;
	if (line->kind != kind || line->state != LEA_VICTIM ||
	    line->used != ftl->ssd->sp.pgs_per_line ||
	    line->vpc + line->ipc != line->used)
		return lea_bad(ftl);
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
	line->state = LEA_GC_BUSY;
	*result = line;
	return 0;
}

static int lea_erase_line(struct lea_ftl *ftl, struct lea_line *line,
			   struct lea_io_ctx *ctx)
{
	struct ssdparams *sp = &ftl->ssd->sp;
	struct lea_pool *pool = &ftl->pool[line->kind];
	u32 ch, lun, pg;

	if (line->state != LEA_GC_BUSY || line->vpc || line->ipc != sp->pgs_per_line)
		return lea_bad(ftl);
	for (ch = 0; ch < sp->nchs; ch++) {
		for (lun = 0; lun < sp->luns_per_ch; lun++) {
			struct ppa p = { .ppa = 0 };
			struct nand_block *blk;
			u64 ready = ctx->ready_ns, done;

			p.g.ch = ch;
			p.g.lun = lun;
			p.g.blk = line->id;
			blk = get_blk(ftl->ssd, &p);
			if (blk->vpc || blk->ipc != sp->pgs_per_blk)
				return lea_bad(ftl);
			/* Protect every program/read already submitted to this block.
			 * Erases of independent LUNs share a stage start, not each other's
			 * completion time. Destination/metadata commits were joined by GC. */
			for (pg = 0; pg < sp->pgs_per_blk; pg += ftl->group_pages) {
				struct lea_unit_timing *unit;

				p.g.pg = pg;
				unit = lea_unit(ftl, p);
				ready = max(ready, max(unit->ready_ns, unit->read_done_ns));
			}
			p.g.pg = 0;
			done = lea_nand(ftl, ctx, p, NAND_ERASE, 0, true, false, false, ready);
			for (pg = 0; pg < sp->pgs_per_blk; pg++) {
				if (blk->pg[pg].status != PG_INVALID)
					return lea_bad(ftl);
				blk->pg[pg].status = PG_FREE;
				p.g.pg = pg;
				ftl->rmap[lea_ppa2pgidx(ftl, p)] = INVALID_LPN;
				if (!(pg % ftl->group_pages)) {
					struct lea_unit_timing *unit = lea_unit(ftl, p);

					/* Allocation may reuse software FREE pages immediately;
					 * the next physical program still waits for this erase. */
					unit->ready_ns = done;
					unit->read_done_ns = 0;
				}
			}
			blk->vpc = blk->ipc = 0;
			blk->erase_cnt++;
		}
	}
	line->vpc = line->ipc = line->used = 0;
	line->state = LEA_FREE;
	list_add_tail(&line->entry, &pool->free);
	pool->n_free++;
	return 0;
}

/* Scalar physical coordinates include every channel/LUN/block; never fit packed PPA. */
static int lea_from_ppn(struct lea_ftl *ftl, u64 ppn, struct ppa *p)
{
	struct ssdparams *sp = &ftl->ssd->sp;
	u64 rem;

	if (ppn >= sp->tt_pgs)
		return -EUCLEAN;
	p->ppa = 0;
	p->g.ch = div64_u64_rem(ppn, sp->pgs_per_ch, &rem);
	p->g.lun = div64_u64_rem(rem, sp->pgs_per_lun, &rem);
	p->g.blk = div64_u64_rem(rem, sp->pgs_per_blk, &rem);
	p->g.pg = rem;
	return 0;
}

static bool lea_mapping_valid(struct lea_group *g)
{
	struct lea_ftl *ftl = g->owner;
	struct ppa p = g->flash_ppa;
	u32 i;

	if (!lea_valid_ppa(ftl, p, LEA_DATA) || p.g.pg % ftl->group_pages ||
	    p.g.pg + ftl->group_pages > ftl->ssd->sp.pgs_per_blk)
		return false;
	for (i = 0; i < ftl->group_pages; i++, p.g.pg++)
		if (get_pg(ftl->ssd, &p)->status != PG_VALID ||
		    ftl->rmap[lea_ppa2pgidx(ftl, p)] != RMAP_MAPPING)
			return false;
	return true;
}

static u32 lea_group_bytes(const struct lea_group *g)
{
	return LEA_PAGE_HEADER + (g->raw ? g->owner->entries_per_tp * sizeof(struct ppa) :
		g->base_count * sizeof(struct lea_segment)) +
		g->nr_updates * sizeof(struct lea_segment);
}

static u32 lea_base_bytes(const struct lea_group *g)
{
	return g->raw ? g->owner->entries_per_tp * sizeof(struct ppa) :
		g->base_count * sizeof(struct lea_segment);
}

static s64 lea_predict(const struct lea_segment *s, u32 x)
{
	s64 n = s->slope * (x - s->start);
	s64 half = 1LL << (LEA_SLOPE_SHIFT - 1);

	return (s64)s->origin + div_s64(n + (n < 0 ? -half : half), 1 << LEA_SLOPE_SHIFT);
}

static bool lea_matches(struct lea_ftl *ftl, struct ppa p, u64 lpn)
{
	return lea_valid_ppa(ftl, p, LEA_DATA) &&
		get_pg(ftl->ssd, &p)->status == PG_VALID &&
		ftl->rmap[lea_ppa2pgidx(ftl, p)] == lpn;
}

/* One simulated 4KiB OOB/page transfer per sensed flash page, without PCIe.
 * Exact segments need no physical verification. Approximate segments always do. */
static int lea_resolve(struct lea_group *g, const struct lea_segment *s, u32 x,
		       struct ppa *p, struct lea_io_ctx *ctx, bool *model_hit)
{
	struct lea_ftl *ftl = g->owner;
	u64 lpn = g->gid * ftl->entries_per_tp + x;
	s64 predicted = lea_predict(s, x);
	u64 lo, hi, ppn, last_sensed = U64_MAX;

	if (!s->gamma) {
		if (predicted < 0 || lea_from_ppn(ftl, predicted, p) || !lea_matches(ftl, *p, lpn))
			return -ENOENT;
		if (model_hit)
			*model_hit = true;
		return 0;
	}
	lo = max_t(s64, 0, predicted - s->gamma);
	hi = min_t(s64, ftl->ssd->sp.tt_pgs - 1, predicted + s->gamma);
	if (predicted < -(s64)s->gamma || lo > hi)
		return -ENOENT;
	for (ppn = lo; ppn <= hi; ppn++) {
		u64 sensed = div_u64(ppn, ftl->ssd->sp.pgs_per_flashpg);

		if (lea_from_ppn(ftl, ppn, p))
			return -EUCLEAN;
		/* Buffered mappings are exact; approximate probes can skip the
		 * unprogrammed USER unit entirely.
		 */
		if (lea_pending_ppa(ftl, *p))
			continue;
		if (sensed != last_sensed) {
			if (ctx) {
				lea_wait_for(ctx, lea_nand(ftl, ctx, *p, NAND_READ, ftl->ssd->sp.pgsz,
						ftl->data_gc_running, true, false, ctx->ready_ns));
				ftl->stats.oob_verification++;
				nvmev_gc_add(ftl->partition_id, GC_OOB_READS, 1);
			}
			last_sensed = sensed;
		}
		if (lea_matches(ftl, *p, lpn)) {
			if (model_hit)
				*model_hit = predicted == (s64)ppn;
			return 0;
		}
	}
	return -ENOENT;
}

/* New level-0 records precede the compacted level-1 base in version order. */
static int lea_group_lookup(struct lea_group *g, u32 x, struct ppa *p,
			    struct lea_io_ctx *ctx, bool *model_hit)
{
	struct lea_ftl *ftl = g->owner;
	u32 i;
	bool member = false;
	int err;

	if (x >= ftl->entries_per_tp)
		return lea_bad(ftl);
	if (model_hit)
		*model_hit = false;
	if (ctx) {
		lea_wait_for(ctx, g->ready_ns);
		ftl->stats.plr_lookup++;
	}
	for (i = g->nr_updates; i; i--) {
		if (!lea_member(&g->updates[i - 1], x))
			continue;
		member = true;
		err = lea_resolve(g, &g->updates[i - 1], x, p, ctx, model_hit);
		if (!err)
			return 0;
		if (err != -ENOENT)
			return err;
	}
	if (g->raw) {
		*p = ((struct ppa *)g->base)[x];
		if (p->ppa != UNMAPPED_PPA)
			return lea_matches(ftl, *p, g->gid * ftl->entries_per_tp + x) ? 0 : lea_bad(ftl);
	} else {
		const struct lea_segment *s = lea_base_segment(g, x);

		if (s) {
			member = true;
			err = lea_resolve(g, s, x, p, ctx, model_hit);
			if (!err)
				return 0;
			if (err != -ENOENT)
				return err;
		}
	}
	p->ppa = UNMAPPED_PPA;
	return member ? lea_bad(ftl) : 0;
}

static s64 lea_floor(s64 a, u32 b)
{
	return div_s64(a, b) - (a < 0 && a % b != 0);
}

static s64 lea_ceil(s64 a, u32 b)
{
	return div_s64(a, b) + (a > 0 && a % b != 0);
}

/* Sorted, deduplicated input. Each point contributes once to slope constraints
 * and once to final quantized-model validation. A span never exceeds 256 LPNs. */
static u32 haftl_fit(const struct lea_group *g, u32 *mapped, bool *raw)
{
	struct lea_ftl *ftl = g->owner;
	struct lea_segment *out = ftl->encoded;
	struct ppa *points = ftl->points;
	u64 base_lpn = g->gid * ftl->entries_per_tp;
	u32 nr_points = min_t(u64, ftl->entries_per_tp, ftl->logical_pages - base_lpn);
	u32 first = 0, next, last, x, n = 0, limit;
	s64 scale = 1LL << LEA_SLOPE_SHIFT;

	*mapped = 0;
	for (x = 0; x < nr_points; x++)
		*mapped += points[x].ppa != UNMAPPED_PPA;
	limit = (ftl->tp_bytes - LEA_PAGE_HEADER) / sizeof(*out);
	while (first < nr_points) {
		struct lea_segment s = { .start = first, .level = 1 };
		s64 lower = S64_MIN / 2, upper = S64_MAX / 2, slope, dy;
		bool fits = true;

		if (points[first].ppa == UNMAPPED_PPA) {
			first++;
			continue;
		}
		s.origin = lea_ppa2pgidx(ftl, points[first]);
		if (lea_pending_ppa(ftl, points[first])) {
			if (n == limit)
				goto raw;
			s.members[0] = 1;
			out[n++] = s;
			first++;
			continue;
		}
		last = first;
		for (next = first + 1; next < nr_points &&
		     next - first < LEAFTL_FRAME_LPNS; next++) {
			s64 gamma, new_lower, new_upper;

			if (points[next].ppa == UNMAPPED_PPA)
				continue;
			if (lea_pending_ppa(ftl, points[next]))
				break;
			gamma = haftl_gamma(ftl, base_lpn + next);
			dy = (s64)lea_ppa2pgidx(ftl, points[next]) - (s64)s.origin;
			new_lower = max(lower, lea_ceil((dy - gamma) * scale, next - first));
			new_upper = min(upper, lea_floor((dy + gamma) * scale, next - first));
			if (new_lower > new_upper)
				break;
			lower = new_lower;
			upper = new_upper;
			last = next;
		}
		dy = (s64)lea_ppa2pgidx(ftl, points[last]) - (s64)s.origin;
		slope = last == first ? 0 : div_s64(dy * scale, last - first);
		s.slope = clamp_t(s64, slope, lower, upper);
		s.span = last - first;
		for (x = first; x <= last; x++) {
			s64 error, gamma;

			if (points[x].ppa == UNMAPPED_PPA)
				continue;
			error = lea_predict(&s, x) - (s64)lea_ppa2pgidx(ftl, points[x]);
			gamma = haftl_gamma(ftl, base_lpn + x);
			if (error < -gamma || error > gamma) {
				fits = false;
				break;
			}
			/* Freeze a safe lookup radius even if this member later cools or heats up. */
			s.gamma = max_t(s64, s.gamma, abs(error));
			s.members[(x - first) / 64] |= BIT_ULL((x - first) % 64);
		}
		if (!fits) {
			/* Quantization safety net: retain every member as an exact point. */
			for (x = first; x <= last; x++) {
				struct lea_segment one = { .start = x, .level = 1, .members = { 1 } };

				if (points[x].ppa == UNMAPPED_PPA)
					continue;
				if (n == limit)
					goto raw;
				one.origin = lea_ppa2pgidx(ftl, points[x]);
				out[n++] = one;
			}
		} else {
			if (n == limit)
				goto raw;
			out[n++] = s;
		}
		first = next;
	}
	*raw = false;
	return n;
raw:
	/* Exact per-entry format is charged as singleton segments, including holes
	 * in its encoded size. It is the bounded fallback for fragmented mappings. */
	memcpy(ftl->encoded, points, ftl->entries_per_tp * sizeof(*points));
	*raw = true;
	return *mapped;
}

static int lea_writeback(struct lea_group *g, struct lea_io_ctx *ctx);

static int lea_evict(struct lea_group *g, struct lea_io_ctx *ctx)
{
	struct lea_ftl *ftl = g->owner;
	int err;

	if (!g->resident || g->pins)
		return -EBUSY;
	if (g->dirty) {
		err = lea_writeback(g, ctx);
		if (err)
			return err;
		ftl->stats.evict_dirty++;
	} else {
		ftl->stats.evict_clean++;
	}
	list_del_init(&g->lru);
	NVMEV_ASSERT(ftl->cache->resident_segments >= lea_segment_count(g));
	ftl->cache->resident_segments -= lea_segment_count(g);
	g->resident = false;
	return 0;
}

/* Protect the caller while writeback/GC can nest on another partition. */
static int lea_make_room(struct lea_group *protected, u32 extra, struct lea_io_ctx *ctx)
{
	struct lea_cache *cache = protected->owner->cache;
	bool loading = !protected->resident;
	int err = 0;

	if ((protected->resident ? lea_segment_count(protected) : 0) + (u64)extra > cache->limit)
		return -ENOSPC;
	protected->pins++;
	while (cache->resident_segments + (loading && protected->resident ? 0 : extra) > cache->limit) {
		struct lea_group *g, *victim = NULL;

		list_for_each_entry_reverse(g, &cache->lru, lru) {
			if (!g->pins) {
				victim = g;
				break;
			}
		}
		if (!victim) {
			/* With long logs, pinned Groups can consume the cache during GC.
			 * Pins prohibit eviction, not rebuilding (GC already updates such
			 * Groups). Compact only histories whose unique-member upper bound
			 * guarantees a smaller result, without any nested allocation/GC. */
			list_for_each_entry_reverse(g, &cache->lru, lru) {
				struct lea_ftl *owner = g->owner;

				if (!g->nr_updates || lea_segment_count(g) <= g->mapped_count)
					continue;
				err = lea_compact(g, NULL);
				if (err)
					goto out;
				owner->stats.capacity_compactions++;
				victim = g; /* Progress: cache accounting has already shrunk. */
				break;
			}
			if (victim)
				continue;
			NVMEV_ERROR("LeaFTL cache exhausted: resident=%llu limit=%llu extra=%u protected_part=%u gid=%llu segments=%u mapped=%u resident_flag=%u\n",
				cache->resident_segments, cache->limit, extra,
				protected->owner->partition_id, protected->gid,
				lea_segment_count(protected), protected->mapped_count,
				protected->resident);
			err = -ENOSPC;
			break;
		}
		err = lea_evict(victim, ctx);
		if (err)
			break;
	}
out:
	protected->pins--;
	return err;
}

static void lea_account(struct lea_group *g, u32 old_count)
{
	struct lea_cache *cache = g->owner->cache;

	if (g->resident) {
		NVMEV_ASSERT(cache->resident_segments >= old_count);
		cache->resident_segments -= old_count;
		cache->resident_segments += lea_segment_count(g);
		cache->peak_segments = max(cache->peak_segments, cache->resident_segments);
		NVMEV_ASSERT(cache->resident_segments <= cache->limit);
	}
}

static int lea_get_group(struct lea_ftl *ftl, u64 gid, struct lea_group **result,
			 struct lea_io_ctx *ctx)
{
	struct lea_group *g;
	int err;

	if (gid >= ftl->n_tpages)
		return lea_bad(ftl);
	g = &ftl->groups[gid];
	if (g->resident) {
		ftl->stats.group_hit++;
		list_move(&g->lru, &ftl->cache->lru);
		lea_wait_for(ctx, g->ready_ns);
		*result = g;
		return 0;
	}
	ftl->stats.group_miss++;
	err = lea_make_room(g, lea_segment_count(g), ctx);
	if (err)
		return err;
	/* Evicting another group may collect a line whose data belongs to g.
	 * That GC can already have faulted g in; never link/account it twice. */
	if (g->resident) {
		list_move(&g->lru, &ftl->cache->lru);
		lea_wait_for(ctx, g->ready_ns);
		*result = g;
		return 0;
	}
	if (g->flash_ppa.ppa != UNMAPPED_PPA) {
		if (!lea_mapping_valid(g))
			return lea_bad(ftl);
		lea_wait_for(ctx, haftl_read_nand(ftl, ctx, g->flash_ppa, ftl->tp_bytes,
			ftl->data_gc_running, true, false, ctx->ready_ns, NULL));
		ftl->stats.mapping_read++;
		nvmev_gc_add(ftl->partition_id, GC_MAPPING_READS, 1);
	} else {
		if (lea_segment_count(g))
			return lea_bad(ftl);
		ftl->stats.unallocated_miss++;
	}
	g->resident = true;
	g->ready_ns = max(g->ready_ns, ctx->ready_ns);
	list_add(&g->lru, &ftl->cache->lru);
	lea_account(g, 0);
	*result = g;
	return 0;
}

/* Rebuild from simulator metadata. Pending data keeps its usual program schedule. */
static int lea_compact(struct lea_group *g, const struct lea_mapping_update *update)
{
	struct lea_ftl *ftl = g->owner;
	u32 i, count, mapped, old_count = lea_segment_count(g), bytes;
	bool raw;
	int err;

	if (!g->resident)
		return lea_bad(ftl);
	for (i = 0; i < ftl->entries_per_tp; i++) {
		if (update && i == update->offset) {
			ftl->points[i] = update->ppa;
			continue;
		}
		err = lea_group_lookup(g, i, &ftl->points[i], NULL, NULL);
		if (err)
			return err;
	}
	count = haftl_fit(g, &mapped, &raw);
	bytes = raw ? ftl->entries_per_tp * sizeof(struct ppa) : count * sizeof(struct lea_segment);
	if (LEA_PAGE_HEADER + bytes > ftl->tp_bytes || count > ftl->cache->limit)
		return -E2BIG;
	/* Fit scratch must not survive eviction, which may run a nested fit. Room
	 * is reserved by the caller for the worst-case number of exact points. */
	if (g->resident && ftl->cache->resident_segments - old_count + count > ftl->cache->limit)
		return -ENOSPC;
	memcpy(g->base, ftl->encoded, bytes);
	g->base_count = count;
	g->mapped_count = mapped;
	g->raw = raw;
	g->nr_updates = 0;
	g->updates = (void *)((u8 *)g->base + bytes);
	g->dirty = true;
	lea_account(g, old_count);
	ftl->stats.compactions++;
	ftl->stats.raw_compactions += raw;
	return 0;
}

/* Keep a bounded reserve before allocating an unpublished data destination.
 * This also prevents nested GC/eviction from invalidating fit scratch or old PPA. */
static u32 lea_update_bound(const struct lea_group *g)
{
	return min_t(u64, g->owner->cache->limit,
		max_t(u64, (u64)lea_segment_count(g) + 1,
			min_t(u64, g->owner->entries_per_tp, (u64)g->mapped_count + 1)));
}

static int lea_prepare_update(struct lea_group *g, struct lea_io_ctx *ctx)
{
	u32 count = lea_segment_count(g), bound = lea_update_bound(g);

	return lea_make_room(g, bound > count ? bound - count : 0, ctx);
}

static bool haftl_reaches_invalid_threshold(const struct lea_group *g, u32 x)
{
	const struct lea_segment *base = g->base;
	const struct ppa *raw = g->base;
	/* The fit output is scratch until a rebuild starts. One bit per LPN
	 * fits in the translation page, which can hold one PPA per LPN.
	 */
	u64 *covered = g->owner->encoded;
	u32 i, invalid = 0;
	bool newly_invalid;

	if (g->nr_updates + 1 < HAFTL_INVALID_SEGMENT_THRESHOLD)
		return false;
	memset(covered, 0, DIV_ROUND_UP(g->owner->entries_per_tp, 64) * sizeof(*covered));
	for (i = g->nr_updates; i; i--) {
		u32 offset = g->updates[i - 1].start;
		u64 mask = BIT_ULL(offset % 64);

		if ((covered[offset / 64] & mask) || (g->raw && raw[offset].ppa != UNMAPPED_PPA))
			invalid++;
		covered[offset / 64] |= mask;
	}
	newly_invalid = covered[x / 64] & BIT_ULL(x % 64);
	if (g->raw) {
		newly_invalid |= raw[x].ppa != UNMAPPED_PPA;
	} else {
		for (i = 0; i < g->base_count; i++) {
			const struct lea_segment *s = &base[i];
			u32 offset, live = 0, last = 0;

			for (offset = s->start; offset <= s->start + s->span; offset++) {
				if (!lea_member(s, offset) || (covered[offset / 64] & BIT_ULL(offset % 64)))
					continue;
				last = offset;
				if (++live > 1)
					break;
			}
			invalid += !live;
			newly_invalid |= live == 1 && last == x;
		}
	}
	return newly_invalid && invalid + 1 >= HAFTL_INVALID_SEGMENT_THRESHOLD;
}

static int lea_update(struct lea_group *g, u64 lpn, struct ppa p, struct ppa old,
			      bool host_write, struct lea_io_ctx *ctx)
{
	struct lea_ftl *ftl = g->owner;
	u32 old_count = lea_segment_count(g), x = lpn % ftl->entries_per_tp;
	bool threshold;
	int err = 0;

	if (!g->resident || lpn >= ftl->logical_pages || lpn / ftl->entries_per_tp != g->gid ||
	    !lea_valid_ppa(ftl, p, LEA_DATA))
		return lea_bad(ftl);
	threshold = host_write && (old_count + 1 >= HAFTL_TOTAL_SEGMENT_THRESHOLD ||
				   (old.ppa != UNMAPPED_PPA && haftl_reaches_invalid_threshold(g, x)));
	if (threshold || lea_group_bytes(g) + sizeof(struct lea_segment) > ftl->tp_bytes ||
	    ftl->cache->resident_segments == ftl->cache->limit) {
		struct lea_mapping_update update = { .offset = x, .ppa = p };

		err = lea_compact(g, &update);
		if (!err && threshold)
			ftl->stats.threshold_compactions++;
		else if (!err)
			ftl->stats.capacity_compactions++;
	} else {
		struct lea_segment s = { .origin = lea_ppa2pgidx(ftl, p), .start = x,
					 .members = { 1 } };

		g->updates[g->nr_updates++] = s;
		g->mapped_count += old.ppa == UNMAPPED_PPA;
		lea_account(g, old_count);
	}
	if (!err) {
		g->dirty = true;
		g->ready_ns = max(g->ready_ns, ctx->ready_ns);
		g->data_ready_ns = max(g->data_ready_ns, lea_unit(ftl, p)->ready_ns);
	}
	return err;
}

/* Mapping pages occupy one complete program/sensing unit. Both kinds use the
 * same USER/GC write pointers and line pool. Sealing prevents duplicate programs. */
static int lea_program_mapping(struct lea_group *g, bool gc, struct lea_io_ctx *ctx,
			       u64 source_ready_ns)
{
	struct lea_ftl *ftl = g->owner;
	enum lea_path path = gc ? LEA_DATA_GC : LEA_DATA_USER;
	struct lea_wp *wp = &ftl->wp[path];
	struct ppa p, old, iter;
	u64 ready;
	u32 i;
	int err;

	if (lea_group_bytes(g) > ftl->tp_bytes)
		return -E2BIG;
	err = lea_seal_data_group(ftl, path, ctx);
	if (err)
		return err;
	if (gc || ftl->data_gc_running) {
		path = LEA_DATA_GC;
		wp = &ftl->wp[path];
		err = lea_seal_data_group(ftl, path, ctx);
		if (!err)
			err = lea_prepare_wp(ftl, path);
	} else {
		err = lea_ensure_space(ftl, LEA_DATA, ctx);
	}
	if (err)
		return err;
	p = lea_line_ppa(ftl, wp->line->id, wp->next);
	if (p.g.pg % ftl->group_pages)
		return lea_bad(ftl);
	/* Space acquisition may have moved the old mapping page. Read GMD now. */
	old = g->flash_ppa;
	if (old.ppa != UNMAPPED_PPA && !lea_mapping_valid(g))
		return lea_bad(ftl);
	iter = p;
	for (i = 0; i < ftl->group_pages; i++, iter.g.pg++) {
		err = lea_mark_page(ftl, iter, PG_VALID);
		if (err)
			return err;
		ftl->rmap[lea_ppa2pgidx(ftl, iter)] = RMAP_MAPPING;
		err = lea_advance_wp(ftl, path);
		if (err)
			return err;
	}
	ready = max(ctx->ready_ns, source_ready_ns);
	/* Relocation copies the Flash base, not the possibly newer dirty model.
	 * Only a new model writeback depends on that model's referenced data. */
	if (!gc)
		ready = max(ready, max(g->ready_ns, g->data_ready_ns));
	lea_nand(ftl, ctx, p, NAND_WRITE, ftl->tp_bytes,
		 gc || ftl->data_gc_running, !gc, false, ready);
	g->flash_ppa = p;
	if (old.ppa != UNMAPPED_PPA) {
		for (i = 0; i < ftl->group_pages; i++, old.g.pg++) {
			if (ftl->rmap[lea_ppa2pgidx(ftl, old)] != RMAP_MAPPING)
				return lea_bad(ftl);
			err = lea_mark_page(ftl, old, PG_INVALID);
			if (err)
				return err;
			ftl->rmap[lea_ppa2pgidx(ftl, old)] = INVALID_LPN;
		}
	}
	ftl->stats.mapping_write++;
	ftl->stats.tp_program_bytes += ftl->tp_bytes;
	return 0;
}

static int lea_writeback(struct lea_group *g, struct lea_io_ctx *ctx)
{
	int err;

	if (!g->dirty)
		return 0;
	g->pins++;
	err = lea_seal_data_group(g->owner, LEA_DATA_USER, ctx);
	if (!err)
		err = lea_program_mapping(g, false, ctx, 0);
	if (!err) {
		/* Dirty eviction remains synchronous; unrelated data programs are
		 * not part of this wait. The page-tail sealing rule is unchanged. */
		lea_wait_for(ctx, lea_unit(g->owner, g->flash_ppa)->ready_ns);
		g->ready_ns = max(g->ready_ns, ctx->ready_ns);
		g->dirty = false;
	}
	g->pins--;
	return err;
}

static struct lea_group *lea_mapping_owner(struct lea_ftl *ftl, struct ppa p)
{
	u64 gid;

	for (gid = 0; gid < ftl->n_tpages; gid++)
		if (ftl->groups[gid].flash_ppa.ppa == p.ppa)
			return &ftl->groups[gid];
	return NULL;
}

static int lea_delta_cmp(const void *a, const void *b)
{
	const struct lea_gc_delta *x = a, *y = b;

	return (x->lpn > y->lpn) - (x->lpn < y->lpn);
}

static int lea_apply_gc_deltas(struct lea_ftl *ftl, struct lea_io_ctx *ctx)
{
	u32 i;
	u64 commit_start = ctx->ready_ns, commit_done = ctx->ready_ns;
	int err;

	/* Visit each Group once, bounding dirty evictions during a collection. */
	sort(ftl->deltas, ftl->nr_deltas, sizeof(*ftl->deltas), lea_delta_cmp, NULL);
	for (i = 0; i < ftl->nr_deltas; i++) {
		struct lea_gc_delta *d = &ftl->deltas[i];
		struct lea_group *g;
		struct ppa mapped;

		ctx->ready_ns = commit_start;
		err = lea_get_group(ftl, d->lpn / ftl->entries_per_tp, &g, ctx);
		if (err)
			return err;
		g->pins++;
		err = lea_prepare_update(g, ctx);
		if (!err)
			err = lea_group_lookup(g, d->lpn % ftl->entries_per_tp, &mapped, ctx, NULL);
		if (!err && (mapped.ppa != d->old_ppa.ppa ||
		    get_pg(ftl->ssd, &d->old_ppa)->status != PG_VALID ||
		    get_pg(ftl->ssd, &d->new_ppa)->status != PG_VALID))
			err = lea_bad(ftl);
		if (!err)
			err = lea_update(g, d->lpn, d->new_ppa, d->old_ppa, false, ctx);
		if (!err) {
			ftl->rmap[lea_ppa2pgidx(ftl, d->new_ppa)] = d->lpn;
			err = lea_mark_page(ftl, d->old_ppa, PG_INVALID);
			ftl->rmap[lea_ppa2pgidx(ftl, d->old_ppa)] = INVALID_LPN;
		}
		g->pins--;
		if (err)
			return err;
		commit_done = max(commit_done, ctx->ready_ns);
		ftl->stats.data_gc_moved++;
	}
	lea_wait_for(ctx, commit_done);
	ftl->nr_deltas = 0;
	return 0;
}

static int lea_data_gc(struct lea_ftl *ftl, struct lea_io_ctx *ctx)
{
	struct ssdparams *sp = &ftl->ssd->sp;
	struct lea_line *victim;
	u32 offset, i;
	u64 before, blocking_start;
	struct nvmev_gc_event event;
	u64 data_before = ftl->stats.data_gc_moved;
	u64 mapping_before = ftl->stats.mapping_gc_moved;
	int err;

	if (ftl->data_gc_running || ftl->nr_deltas || ftl->pending[LEA_DATA_GC].used)
		return lea_bad(ftl);
	err = lea_seal_data_group(ftl, LEA_DATA_USER, ctx);
	if (err)
		return err;
	ctx->blocking_ns = max(ctx->blocking_ns, ctx->ready_ns);
	err = lea_gc_victim(ftl, LEA_DATA, &victim);
	if (err)
		return err;
	nvmev_gc_begin(&event, ftl->partition_id, GC_SHARED, ctx->ready_ns);
	event.victims = 1;
	event.victim_ids[0] = victim->id;
	event.valid_bytes = (u64)victim->vpc * sp->pgsz;
	blocking_start = max(ctx->blocking_ns, ctx->ready_ns);
	ftl->data_gc_running = true;
	ftl->gc_done_ns = ctx->ready_ns;
	before = lea_free_slots(ftl, LEA_DATA);
	for (offset = 0; offset < sp->pgs_per_line; offset += ftl->group_pages) {
		struct ppa first = lea_line_ppa(ftl, victim->id, offset), p = first;
		struct haftl_read_targets targets = { .count = 0 };
		u64 read_done;
		u32 valid = 0;
		bool mapping = false;

		for (i = 0; i < ftl->group_pages; i++, p.g.pg++) {
			int status = get_pg(ftl->ssd, &p)->status;

			if (status == PG_FREE) {
				err = lea_bad(ftl);
				goto out;
			}
			if (status == PG_VALID) {
				u64 lpn = ftl->rmap[lea_ppa2pgidx(ftl, p)];

				valid++;
				mapping |= lpn == RMAP_MAPPING;
				if (lpn < ftl->logical_pages)
					targets.lpns[targets.count++] = lpn;
			}
		}
		if (!valid)
			continue;
		read_done = haftl_read_nand(ftl, ctx, first, (u64)valid * sp->pgsz,
					   true, false, false, ctx->ready_ns,
					   mapping ? NULL : &targets);
		ftl->stats.gc_read_bytes += (u64)valid * sp->pgsz;
		if (mapping) {
			struct lea_group *g = lea_mapping_owner(ftl, first);

			if (!g) {
				/* An obsolete mapping page has no live GMD reference. */
				p = first;
				for (i = 0; i < ftl->group_pages; i++, p.g.pg++) {
					if (get_pg(ftl->ssd, &p)->status != PG_VALID)
						continue;
					if (ftl->rmap[lea_ppa2pgidx(ftl, p)] != RMAP_MAPPING) {
						err = lea_bad(ftl);
						goto out;
					}
					err = lea_mark_page(ftl, p, PG_INVALID);
					if (err)
						goto out;
					ftl->rmap[lea_ppa2pgidx(ftl, p)] = INVALID_LPN;
				}
				continue;
			}
			if (valid != ftl->group_pages) {
				err = lea_bad(ftl);
				goto out;
			}
			/* Move only the GMD base. A dirty resident version remains dirty;
			 * relocation never runs PLR, changes residency, or moves its LRU. */
			err = lea_program_mapping(g, true, ctx, read_done);
			if (err)
				goto out;
			ftl->stats.mapping_gc_moved++;
			continue;
		}
		p = first;
		for (i = 0; i < ftl->group_pages; i++, p.g.pg++) {
			struct lea_gc_delta *d;
			u64 lpn;

			if (get_pg(ftl->ssd, &p)->status != PG_VALID)
				continue;
			lpn = ftl->rmap[lea_ppa2pgidx(ftl, p)];
			if (lpn >= ftl->logical_pages || ftl->nr_deltas >= sp->pgs_per_line) {
				err = lea_bad(ftl);
				goto out;
			}
			err = lea_prepare_wp(ftl, LEA_DATA_GC);
			if (err)
				goto out;
			d = &ftl->deltas[ftl->nr_deltas];
			d->lpn = lpn;
			d->old_ppa = p;
			err = lea_append_data(ftl, LEA_DATA_GC, lpn, &d->new_ppa, ctx, read_done);
			if (err)
				goto out;
			ftl->nr_deltas++;
			if (ftl->pending[LEA_DATA_GC].used == ftl->group_pages) {
				err = lea_seal_data_group(ftl, LEA_DATA_GC, ctx);
				if (err)
					goto out;
			}
		}
	}
	err = lea_seal_data_group(ftl, LEA_DATA_GC, ctx);
	if (!err) {
		/* All copied units must be programmed before their L2P publication. */
		lea_wait_for(ctx, ftl->gc_done_ns);
		err = lea_apply_gc_deltas(ftl, ctx);
	}
	if (!err) {
		/* Include metadata writes/reads issued by cache pressure in commit. */
		lea_wait_for(ctx, ftl->gc_done_ns);
		err = lea_erase_line(ftl, victim, ctx);
	}
	if (!err) {
		lea_wait_for(ctx, ftl->gc_done_ns);
		ftl->stats.data_gc_runs++;
		ftl->stats.reclaimed_pages += lea_free_slots(ftl, LEA_DATA) > before ?
			lea_free_slots(ftl, LEA_DATA) - before : 0;
	}
out:
	if (err)
		ftl->faulted = true;
	event.lines = !err;
	event.data_bytes = (ftl->stats.data_gc_moved - data_before) * sp->pgsz;
	event.mapping_bytes = (ftl->stats.mapping_gc_moved - mapping_before) * ftl->tp_bytes;
	event.net_bytes = ((s64)lea_free_slots(ftl, LEA_DATA) - (s64)before) * sp->pgsz;
	nvmev_gc_end(&event, err, ftl->gc_done_ns,
		     max(ctx->blocking_ns, blocking_start) - blocking_start);
	ftl->data_gc_running = false;
	return err;
}

static int lea_verify_bad(unsigned int line)
{
	NVMEV_ERROR("HAFTL consistency check failed at line %u\n", line);
	return -EUCLEAN;
}

static int lea_verify(struct lea_ftl *ftls, u32 nr_parts)
{
	struct lea_cache *cache = ftls[0].cache;
	struct lea_group *g;
	u64 resident = 0, linked = 0, total_groups = 0;
	u32 part;

	for (part = 0; part < nr_parts; part++)
		total_groups += ftls[part].n_tpages;
	list_for_each_entry(g, &cache->lru, lru) {
		if (++linked > total_groups || !g->resident || g->pins)
			return lea_verify_bad(__LINE__);
		resident += lea_segment_count(g);
	}
	if (resident != cache->resident_segments || resident > cache->limit)
		return lea_verify_bad(__LINE__);
	linked = 0;
	for (part = 0; part < nr_parts; part++) {
		struct lea_ftl *ftl = &ftls[part];
		struct ssdparams *sp = &ftl->ssd->sp;
		u64 gid, lpn, ppn;
		u32 line, ch, lun, pg, free = 0, full = 0, victims = 0;

		if (ftl->faulted || ftl->data_gc_running || ftl->nr_deltas ||
		    ftl->pending[LEA_DATA_GC].used)
			return lea_verify_bad(__LINE__);
		for (gid = 0; gid < ftl->n_tpages; gid++) {
			u32 mapped_count = 0;

			g = &ftl->groups[gid];
			if (g->pins || g->owner != ftl || g->gid != gid ||
			    (!g->resident && (g->dirty || !list_empty(&g->lru))) ||
			    g->updates != (void *)((u8 *)g->base + lea_base_bytes(g)) ||
			    lea_group_bytes(g) > ftl->tp_bytes)
				return lea_verify_bad(__LINE__);
			linked += g->resident;
			if (g->flash_ppa.ppa != UNMAPPED_PPA) {
				struct ppa p = g->flash_ppa;
				u32 i;

				if (!lea_valid_ppa(ftl, p, LEA_DATA) || p.g.pg % ftl->group_pages)
					return lea_verify_bad(__LINE__);
				for (i = 0; i < ftl->group_pages; i++, p.g.pg++)
					if (get_pg(ftl->ssd, &p)->status != PG_VALID ||
					    ftl->rmap[lea_ppa2pgidx(ftl, p)] != RMAP_MAPPING)
						return lea_verify_bad(__LINE__);
			}
			for (lpn = gid * ftl->entries_per_tp;
			     lpn < (gid + 1) * ftl->entries_per_tp; lpn++) {
				struct ppa p;

				if (lea_group_lookup(g, lpn % ftl->entries_per_tp, &p, NULL, NULL) ||
				    (lpn >= ftl->logical_pages && p.ppa != UNMAPPED_PPA))
					return lea_verify_bad(__LINE__);
				mapped_count += p.ppa != UNMAPPED_PPA;
			}
			if (mapped_count != g->mapped_count)
				return lea_verify_bad(__LINE__);
		}
		for (line = 0; line < sp->tt_lines; line++) {
			struct lea_line *ln = &ftl->lines[line];
			u32 vpc = 0, ipc = 0, owners = 0, path;

			free += ln->state == LEA_FREE;
			full += ln->state == LEA_FULL;
			victims += ln->state == LEA_VICTIM;
			if (ln->state >= LEA_GC_BUSY || ln->used > sp->pgs_per_line)
				return lea_verify_bad(__LINE__);
			for (path = 0; path < 2; path++) {
				if (ftl->wp[path].line == ln) {
					owners++;
					if (ftl->wp[path].next != ln->used)
						return lea_verify_bad(__LINE__);
				}
			}
			if ((ln->state == LEA_ACTIVE && owners != 1) ||
			    (ln->state != LEA_ACTIVE && owners) ||
			    (ln->state == LEA_FREE && ln->used) ||
			    ((ln->state == LEA_FULL || ln->state == LEA_VICTIM) &&
			     ln->used != sp->pgs_per_line))
				return lea_verify_bad(__LINE__);
			if (ln->state == LEA_VICTIM && (!ln->pos ||
			    ln->pos >= ftl->pool[LEA_DATA].victim->size ||
			    ftl->pool[LEA_DATA].victim->d[ln->pos] != ln))
				return lea_verify_bad(__LINE__);
			for (ch = 0; ch < sp->nchs; ch++) {
				for (lun = 0; lun < sp->luns_per_ch; lun++) {
					struct ppa p = { .ppa = 0 };
					struct nand_block *blk;
					u32 bv = 0, bi = 0;

					p.g.ch = ch;
					p.g.lun = lun;
					p.g.blk = line;
					blk = get_blk(ftl->ssd, &p);
					for (pg = 0; pg < sp->pgs_per_blk; pg++) {
						u64 offset = ((pg / ftl->group_pages) * sp->tt_luns +
							      lun * sp->nchs + ch) * ftl->group_pages +
							     pg % ftl->group_pages;
						struct ppa mapped;
						int status = blk->pg[pg].status;

						p.g.pg = pg;
						if (status < PG_FREE || status > PG_VALID ||
						    ((offset < ln->used) == (status == PG_FREE)))
							return lea_verify_bad(__LINE__);
						bv += status == PG_VALID;
						bi += status == PG_INVALID;
						ppn = lea_ppa2pgidx(ftl, p);
						lpn = ftl->rmap[ppn];
						if (status != PG_VALID) {
							if (lpn != INVALID_LPN)
								return lea_verify_bad(__LINE__);
						} else if (lpn == RMAP_MAPPING) {
							struct ppa base = p;

							base.g.pg -= pg % ftl->group_pages;
							if (!lea_mapping_owner(ftl, base))
								return lea_verify_bad(__LINE__);
						} else {
							if (lpn >= ftl->logical_pages ||
							    lea_group_lookup(&ftl->groups[lpn / ftl->entries_per_tp],
								lpn % ftl->entries_per_tp, &mapped, NULL, NULL) ||
							    mapped.ppa != p.ppa)
								return lea_verify_bad(__LINE__);
						}
					}
					if (bv != blk->vpc || bi != blk->ipc)
						return lea_verify_bad(__LINE__);
					vpc += bv;
					ipc += bi;
				}
			}
			if (vpc != ln->vpc || ipc != ln->ipc || vpc + ipc != ln->used ||
			    (ln->state == LEA_FULL && ipc))
				return lea_verify_bad(__LINE__);
		}
		if (free != ftl->pool[LEA_DATA].n_free || full != ftl->pool[LEA_DATA].n_full ||
		    victims != ftl->pool[LEA_DATA].n_victim ||
		    victims != pqueue_size(ftl->pool[LEA_DATA].victim) ||
		    !pqueue_is_valid(ftl->pool[LEA_DATA].victim))
			return lea_verify_bad(__LINE__);
	}
	/* Match the number of resident groups as well as their segment sum. */
	list_for_each_entry(g, &cache->lru, lru) {
		if (!linked--)
			return lea_verify_bad(__LINE__);
	}
	return linked ? -EUCLEAN : 0;
}

static void lea_report(struct lea_ftl *ftl)
{
	u64 gid, segments = 0;

	if (!ftl->groups)
		return;
	for (gid = 0; gid < ftl->n_tpages; gid++)
		segments += lea_segment_count(&ftl->groups[gid]);
	NVMEV_INFO("HAFTL part=%u group_hit=%llu group_miss=%llu mapping_read=%llu mapping_write=%llu clean_eviction=%llu dirty_eviction=%llu resident_segments=%llu max=%llu peak=%llu segment_count=%llu PLR_lookup=%llu OOB_verification=%llu GC_data_move=%llu GC_mapping_move=%llu\n",
		ftl->partition_id, ftl->stats.group_hit, ftl->stats.group_miss,
		ftl->stats.mapping_read, ftl->stats.mapping_write, ftl->stats.evict_clean,
		ftl->stats.evict_dirty, ftl->cache->resident_segments, ftl->cache->limit,
		ftl->cache->peak_segments, segments, ftl->stats.plr_lookup,
		ftl->stats.oob_verification, ftl->stats.data_gc_moved, ftl->stats.mapping_gc_moved);
	NVMEV_INFO("HAFTL part=%u compactions=%llu capacity_compactions=%llu threshold_compactions=%llu\n",
		ftl->partition_id, ftl->stats.compactions, ftl->stats.capacity_compactions,
		ftl->stats.threshold_compactions);
}

static int lea_init_ftl(struct lea_ftl *ftl)
{
	struct ssdparams *sp = &ftl->ssd->sp;
	struct lea_pool *pool = &ftl->pool[LEA_DATA];
	u64 gid;
	u32 i;

	ftl->groups = kvcalloc(ftl->n_tpages, sizeof(*ftl->groups), GFP_KERNEL);
	ftl->group_payload = kvcalloc(ftl->n_tpages, ftl->tp_bytes, GFP_KERNEL);
	ftl->points = kvmalloc_array(ftl->entries_per_tp, sizeof(*ftl->points), GFP_KERNEL);
	ftl->encoded = kvmalloc(ftl->tp_bytes, GFP_KERNEL);
	ftl->rmap = kvmalloc_array(sp->tt_pgs, sizeof(*ftl->rmap), GFP_KERNEL);
	ftl->unit_timing = kvcalloc(div_u64(sp->tt_pgs, ftl->group_pages),
				   sizeof(*ftl->unit_timing), GFP_KERNEL);
	ftl->lines = kvcalloc(sp->tt_lines, sizeof(*ftl->lines), GFP_KERNEL);
	ftl->deltas = kvmalloc_array(sp->pgs_per_line, sizeof(*ftl->deltas), GFP_KERNEL);
	if (!ftl->groups || !ftl->group_payload || !ftl->points || !ftl->encoded ||
	    !ftl->rmap || !ftl->unit_timing || !ftl->lines || !ftl->deltas)
		return -ENOMEM;
	memset(ftl->rmap, 0xff, array_size(sp->tt_pgs, sizeof(*ftl->rmap)));
	for (gid = 0; gid < ftl->n_tpages; gid++) {
		struct lea_group *g = &ftl->groups[gid];

		g->owner = ftl;
		g->gid = gid;
		g->flash_ppa.ppa = UNMAPPED_PPA;
		g->base = (u8 *)ftl->group_payload + gid * ftl->tp_bytes;
		g->updates = g->base;
		INIT_LIST_HEAD(&g->lru);
	}
	INIT_LIST_HEAD(&pool->free);
	INIT_LIST_HEAD(&pool->full);
	pool->n_lines = sp->tt_lines;
	pool->victim = pqueue_init(pool->n_lines, lea_cmp_pri, lea_get_pri,
				   lea_set_pri, lea_get_pos, lea_set_pos);
	if (!pool->victim)
		return -ENOMEM;
	for (i = 0; i < sp->tt_lines; i++) {
		struct lea_line *line = &ftl->lines[i];

		line->id = i;
		line->state = LEA_FREE;
		INIT_LIST_HEAD(&line->entry);
		list_add_tail(&line->entry, &pool->free);
		pool->n_free++;
	}
	NVMEV_INFO("HAFTL part=%u LPN=%llu groups=%llu gmd_slots=%llu span=%u mapping_page=%u op_percent=%llu segment_limit=%llu (namespace)\n",
		ftl->partition_id, ftl->logical_pages, ftl->n_tpages, ftl->n_tpages,
		ftl->entries_per_tp, ftl->tp_bytes, (u64)LEAFTL_OP_PERCENT, ftl->cache->limit);
	NVMEV_INFO("HAFTL part=%u invalid_segment_threshold=%u total_segment_threshold=%u\n",
		ftl->partition_id, HAFTL_INVALID_SEGMENT_THRESHOLD, HAFTL_TOTAL_SEGMENT_THRESHOLD);
	return 0;
}

static void lea_remove_parts(struct lea_ftl *ftls, u32 nr_parts)
{
	struct haftl_namespace *state;
	u32 i;

	if (!ftls)
		return;
	state = haftl_namespace(&ftls[0]);
	/* Detach shared channel-independent resources before freeing their owner. */
	for (i = 1; i < nr_parts; i++) {
		if (!ftls[i].ssd || !ftls[0].ssd)
			continue;
		if (ftls[i].ssd->pcie == ftls[0].ssd->pcie)
			ftls[i].ssd->pcie = NULL;
		if (ftls[i].ssd->write_buffer == ftls[0].ssd->write_buffer)
			ftls[i].ssd->write_buffer = NULL;
	}
	for (i = 0; i < nr_parts; i++) {
		struct lea_ftl *ftl = &ftls[i];

		/* Only a completely initialized FTL can be reported. */
		if (ftl->pool[LEA_DATA].victim)
			lea_report(ftl);
		if (ftl->pool[LEA_DATA].victim)
			pqueue_free(ftl->pool[LEA_DATA].victim);
		kvfree(ftl->deltas);
		kvfree(ftl->lines);
		kvfree(ftl->rmap);
		kvfree(ftl->unit_timing);
		kvfree(ftl->encoded);
		kvfree(ftl->points);
		kvfree(ftl->group_payload);
		kvfree(ftl->groups);
		ssd_remove(ftl->ssd);
		kfree(ftl->ssd);
	}
	kvfree(state->hot.lpns);
	kvfree(state->touched.lpns);
	kvfree(state->hot_bits);
	kvfree(state->counts);
	kfree(state);
	kfree(ftls);
}

static int lea_plan_groups(struct lea_ftl *ftl, const struct ssdparams *sp,
			   u64 logical_pages, u64 span)
{
	u64 mapping_slots, low_free;

	if (!logical_pages)
		return -EINVAL;
	ftl->logical_pages = logical_pages;
	ftl->group_pages = sp->pgs_per_oneshotpg;
	ftl->tp_bytes = sp->pgsz * ftl->group_pages;
	if (ftl->tp_bytes <= LEA_PAGE_HEADER || !span ||
	    span > (ftl->tp_bytes - LEA_PAGE_HEADER) / sizeof(struct ppa))
		return -E2BIG;
	ftl->entries_per_tp = span;
	ftl->n_tpages = DIV_ROUND_UP_ULL(logical_pages, span);
	if (ftl->n_tpages > SIZE_MAX / ftl->tp_bytes ||
	    ftl->n_tpages > SIZE_MAX / sizeof(*ftl->groups))
		return -E2BIG;
	mapping_slots = ftl->n_tpages * ftl->group_pages;
	/* Allow one GC to write all initially dirty Groups plus those dirtied by
	 * moved data, with space for copies, padding and an emergency line.
	 */
	low_free = DIV_ROUND_UP_ULL(mapping_slots, sp->pgs_per_line) + ftl->group_pages + 3;
	if (low_free >= sp->tt_lines ||
	    logical_pages + mapping_slots + (low_free + 2) * sp->pgs_per_line +
	    (u64)(ftl->group_pages - 1) * sp->tt_lines >= sp->tt_pgs)
		return -ENOSPC;
	ftl->low_free = low_free;
	return 0;
}

static int lea_init_namespace(struct nvmev_ns *ns, const struct nvmev_ftl_init_args *args)
{
	struct ssdparams sp;
	struct lea_ftl *ftls;
	struct haftl_namespace *state;
	u64 size = div64_u64(args->physical_size * 100, 100ULL + LEAFTL_OP_PERCENT);
	u64 n = DIV_ROUND_UP_ULL(BYTE_TO_LBA(size), 4096 / LBA_SIZE);
	u64 segment_limit = nvmev_ftl_cache_entries(args->physical_size);
	u32 i;
	int err;

	if (!segment_limit)
		return -ENOSPC;
	if (n < SSD_PARTITIONS)
		return -EINVAL;
	err = ssd_init_params(&sp, args->physical_size, SSD_PARTITIONS);
	if (err)
		return err;
	/* This branch's sensing/program units coincide (MLC). Reject other geometry
	 * explicitly until its multi-sensing-unit program rules are implemented. */
	if (!is_power_of_2(sp.pgs_per_oneshotpg) ||
	    sp.pgs_per_flashpg != sp.pgs_per_oneshotpg || sp.pls_per_lun != 1 ||
	    sp.pgs_per_oneshotpg > HAFTL_MAX_READ_TARGETS ||
	    sp.pgs_per_blk % sp.pgs_per_oneshotpg ||
	    sp.pgs_per_line % sp.pgs_per_oneshotpg ||
	    sp.tt_pgs > (S64_MAX >> (LEA_SLOPE_SHIFT + 8)) ||
	    sp.write_buffer_size < (PAGE_SIZE << MDTS) + (u64)sp.pgsz +
		(u64)SSD_PARTITIONS * (sp.pgs_per_oneshotpg - 1) * sp.pgsz)
		return -EINVAL;
	ftls = kcalloc(SSD_PARTITIONS, sizeof(*ftls), GFP_KERNEL);
	state = kzalloc(sizeof(*state), GFP_KERNEL);
	if (!ftls || !state) {
		kfree(ftls);
		kfree(state);
		return -ENOMEM;
	}
	INIT_LIST_HEAD(&state->cache.lru);
	state->cache.limit = segment_limit;
	ftls[0].cache = &state->cache;
	/* Geometry validation above made the read and program unit sizes equal. */
	err = haftl_init_heat(state, n, sp.pgs_per_flashpg);
	if (err)
		goto fail;
	for (i = 0; i < SSD_PARTITIONS; i++) {
		struct lea_ftl *ftl = &ftls[i];

		ftl->cache = &state->cache;
		ftl->partition_id = i;
		err = lea_plan_groups(ftl, &sp, n / SSD_PARTITIONS + (i < n % SSD_PARTITIONS),
				      LEAFTL_GROUP_LPNS);
		if (err)
			goto fail;
		ftl->ssd = kzalloc(sizeof(*ftl->ssd), GFP_KERNEL);
		if (!ftl->ssd) {
			err = -ENOMEM;
			goto fail;
		}
		err = ssd_init(ftl->ssd, &sp, args->cpu_nr_dispatcher);
		if (err)
			goto fail;
		if (i) {
			kfree(ftl->ssd->pcie->perf_model);
			kfree(ftl->ssd->pcie);
			kfree(ftl->ssd->write_buffer);
			ftl->ssd->pcie = ftls[0].ssd->pcie;
			ftl->ssd->write_buffer = ftls[0].ssd->write_buffer;
		}
		err = lea_init_ftl(ftl);
		if (err)
			goto fail;
	}
	ns->id = args->id;
	ns->mapped = args->mapped_addr;
	ns->size = size;
	ns->csi = NVME_CSI_NVM;
	ns->nr_parts = SSD_PARTITIONS;
	ns->ftls = ftls;
	NVMEV_INFO("HAFTL ns=%u hot_gamma=%u cold_gamma=%u flash_reads_per_window=%u\n",
		   ns->id + 1, HAFTL_HOT_GAMMA, HAFTL_COLD_GAMMA, HAFTL_READS_PER_WINDOW);
	return 0;
fail:
	NVMEV_ERROR("HAFTL initialization rejected: %d\n", err);
	lea_remove_parts(ftls, SSD_PARTITIONS);
	return err;
}

static void lea_remove_namespace(struct nvmev_ns *ns)
{
	lea_remove_parts(ns->ftls, ns->nr_parts);
	ns->ftls = NULL;
}

static int lea_drain_part(struct lea_ftl *ftl, struct lea_io_ctx *ctx)
{
	u64 gid;
	u64 drain_ready = ctx->ready_ns;
	int err = lea_seal_data_group(ftl, LEA_DATA_USER, ctx);

	if (err)
		return err;
	for (gid = 0; gid < ftl->n_tpages; gid++) {
		ctx->ready_ns = drain_ready;
		err = lea_writeback(&ftl->groups[gid], ctx);
		if (err)
			return err;
	}
	lea_wait_for(ctx, max(ftl->nand_latest_ns, ssd_next_idle_time(ftl->ssd)));
	return 0;
}

/* A writeback can collect data and dirty an earlier Group/partition. Drain
 * again until the namespace is clean, rather than ending after a single pass. */
static int lea_drain_namespace(struct lea_ftl *ftls, u32 nr_parts, struct lea_io_ctx *ctx)
{
	u64 passes = 1;
	u64 drain_ready = ctx->ready_ns;
	u32 part;
	int err;

	for (part = 0; part < nr_parts; part++)
		passes += ftls[part].n_tpages + ftls[part].ssd->sp.tt_lines;
	while (passes--) {
		bool dirty = false;

		for (part = 0; part < nr_parts; part++) {
			ctx->ready_ns = drain_ready;
			err = lea_drain_part(&ftls[part], ctx);
			if (err)
				return err;
		}
		for (part = 0; part < nr_parts; part++) {
			u64 gid;

			for (gid = 0; gid < ftls[part].n_tpages; gid++)
				dirty |= ftls[part].groups[gid].dirty;
		}
		if (!dirty)
			return 0;
	}
	return -ENOSPC;
}

static int lea_write_one(struct lea_ftl *ftl, u64 lpn, struct lea_io_ctx *ctx)
{
	struct lea_group *g;
	struct ppa old, p;
	u64 attempt = 0;
	int err = lea_get_group(ftl, lpn / ftl->entries_per_tp, &g, ctx);

	if (err)
		return err;
	g->pins++;
	/* Eviction may consume the last USER slot; GC may patch this pinned group.
	 * Obtain both mapping headroom and a WP before taking the old PPA snapshot. */
	do {
		if (++attempt > ftl->n_tpages + 2) {
			err = -ENOSPC;
			goto out;
		}
		err = lea_prepare_update(g, ctx);
		if (!err)
			err = lea_ensure_space(ftl, LEA_DATA, ctx);
		if (err)
			goto out;
	} while (ftl->cache->resident_segments - lea_segment_count(g) +
		 lea_update_bound(g) > ftl->cache->limit);
	err = lea_group_lookup(g, lpn % ftl->entries_per_tp, &old, ctx, NULL);
	if (err)
		goto out;
	err = lea_append_data(ftl, LEA_DATA_USER, lpn, &p, ctx, ctx->ready_ns);
	if (err)
		goto out;
	err = lea_update(g, lpn, p, old, true, ctx);
	if (err)
		goto out;
	if (old.ppa != UNMAPPED_PPA) {
		err = lea_mark_page(ftl, old, PG_INVALID);
		if (err)
			goto out;
		ftl->rmap[lea_ppa2pgidx(ftl, old)] = INVALID_LPN;
	}
	if (ftl->pending[LEA_DATA_USER].used == ftl->group_pages)
		err = lea_seal_data_group(ftl, LEA_DATA_USER, ctx);
out:
	g->pins--;
	return err;
}

static bool lea_same_flashpg(struct lea_ftl *ftl, struct ppa a, struct ppa b)
{
	return a.h.blk_in_ssd == b.h.blk_in_ssd &&
		a.g.pg / ftl->ssd->sp.pgs_per_flashpg == b.g.pg / ftl->ssd->sp.pgs_per_flashpg;
}

static void lea_issue_read(struct lea_ftl *ftl, struct ppa p, struct haftl_read_targets *targets,
			   u64 ready, struct lea_io_ctx *ctx)
{
	u32 bytes = targets->count * ftl->ssd->sp.pgsz;

	if (!targets->count)
		return;
	haftl_read_nand(ftl, ctx, p, bytes, false, true, true, ready, targets);
	ftl->stats.data_read_bytes += bytes;
	targets->count = 0;
}

static int lea_read_part(struct lea_ftl *ftl, u64 first, u64 end, u32 nr_parts,
			  struct lea_io_ctx *ctx)
{
	struct nvmev_read_hits *hits = &ctx->ret->read_hits;
	struct ppa prev = { .ppa = UNMAPPED_PPA };
	struct haftl_read_targets targets = { .count = 0 };
	u64 lpn, group_ready = ctx->ready_ns;
	u64 request_ready = ctx->ready_ns;
	int err;

	for (lpn = first; lpn <= end; lpn += nr_parts) {
		u64 local = lpn / nr_parts;
		u64 gid = local / ftl->entries_per_tp;
		u64 forward;
		bool resident = ftl->groups[gid].resident;
		bool model_hit, pending;
		struct lea_group *g;
		struct ppa p;

		hits->read_lpns++;
		hits->dram_hits += resident;
		nvmev_gc_add(ftl->partition_id, GC_GROUP_HITS, resident);
		/* Metadata/OOB work for another LPN is not this lookup's dependency. */
		ctx->ready_ns = request_ready;
		/* A Group miss can evict a dirty Group and run data GC. Submit any
		 * saved physical read before that GC can relocate/erase its source. */
		if (!resident)
			lea_issue_read(ftl, prev, &targets, group_ready, ctx);
		err = lea_get_group(ftl, gid, &g, ctx);
		if (err)
			return err;
		err = lea_group_lookup(g, local % ftl->entries_per_tp, &p, ctx, &model_hit);
		if (err)
			return err;
		if (p.ppa == UNMAPPED_PPA)
			continue;
		if (!lea_valid_ppa(ftl, p, LEA_DATA) ||
		    get_pg(ftl->ssd, &p)->status != PG_VALID ||
		    ftl->rmap[lea_ppa2pgidx(ftl, p)] != local)
			return lea_bad(ftl);
		pending = lea_pending_ppa(ftl, p);
		forward = ssd_buffer_read_start(ftl->ssd, p, ctx->ready_ns,
						pending ? ftl->pending[LEA_DATA_USER].ready_ns : 0);
		if (pending && !forward) {
			err = lea_seal_data_group(ftl, LEA_DATA_USER, ctx);
			if (err)
				return err;
			/* Sealing can reorder the unit and change this LPN's PPA. */
			err = lea_group_lookup(g, local % ftl->entries_per_tp, &p, ctx, &model_hit);
			if (err)
				return err;
			if (!lea_valid_ppa(ftl, p, LEA_DATA) ||
			    get_pg(ftl->ssd, &p)->status != PG_VALID ||
			    ftl->rmap[lea_ppa2pgidx(ftl, p)] != local)
				return lea_bad(ftl);
		}
		if (model_hit)
			nvmev_model_hit_set(hits, lpn - hits->first_lpn);
		if (forward) {
			u64 done;

			lea_issue_read(ftl, prev, &targets, group_ready, ctx);
			done = ssd_advance_buffer_read(ftl->ssd, forward, &ctx->ret->latency);
			ctx->blocking_ns = max(ctx->blocking_ns, done);
			ctx->latest_ns = max(ctx->latest_ns, done);
			continue;
		}
		if (targets.count && !lea_same_flashpg(ftl, p, prev))
			lea_issue_read(ftl, prev, &targets, group_ready, ctx);
		if (!targets.count) {
			prev = p;
			group_ready = ctx->ready_ns;
		} else {
			group_ready = max(group_ready, ctx->ready_ns);
		}
		if (targets.count == ARRAY_SIZE(targets.lpns))
			return lea_bad(ftl);
		targets.lpns[targets.count++] = local;
	}
	lea_issue_read(ftl, prev, &targets, group_ready, ctx);
	return 0;
}

static u64 lea_host_part_bytes(u64 first, u64 end, u32 parts, u64 slba, u64 nlb,
			       const struct ssdparams *sp)
{
	u64 lpn, sectors = 0;

	for (lpn = first; lpn <= end; lpn += parts)
		sectors += min(slba + nlb, (lpn + 1) * sp->secs_per_pg) -
			   max(slba, lpn * sp->secs_per_pg);
	return LBA_TO_BYTE(sectors);
}

static bool lea_proc_io(struct nvmev_ns *ns, struct nvmev_request *req,
				struct nvmev_result *ret)
{
	struct lea_ftl *ftls = ns->ftls;
	struct ssdparams *sp = &ftls[0].ssd->sp;
	struct buffer *wbuf = ftls[0].ssd->write_buffer;
	struct nvme_command *cmd = req->cmd;
	u8 opcode = cmd->common.opcode;
	bool write = opcode == nvme_cmd_write;
	bool flush = opcode == nvme_cmd_flush;
	u64 slba = 0, nlb = 0, start = 0, end = 0, xfer_done = req->nsecs_start;
	struct lea_io_ctx ctx = {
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
		ret->read_hits.first_lpn = start;
		ret->read_hits.ns_index = ns->id;
	}
	for (i = 0; i < ns->nr_parts; i++) {
		struct lea_ftl *ftl = &ftls[i];
		u64 first = start + (i + ns->nr_parts - start % ns->nr_parts) % ns->nr_parts;
		u64 lpn;

		if (!flush && first > end)
			continue;
		ctx.ready_ns = xfer_done;
		if (!write && !flush)
			ctx.ready_ns += LBA_TO_BYTE(nlb) <= (u64)sp->pgsz * ns->nr_parts ?
				sp->fw_4kb_rd_lat : sp->fw_rd_lat;
		ctx.blocking_ns = max(ctx.blocking_ns, ctx.ready_ns);
		if (write) {
			ftl->stats.host_write_bytes +=
				lea_host_part_bytes(first, end, ns->nr_parts, slba, nlb, sp);
			for (lpn = first; lpn <= end; lpn += ns->nr_parts) {
				ctx.ready_ns = xfer_done;
				err = lea_write_one(ftl, lpn / ns->nr_parts, &ctx);
				if (err)
					break;
			}
		} else if (!flush) {
			ftl->stats.host_read_bytes +=
				lea_host_part_bytes(first, end, ns->nr_parts, slba, nlb, sp);
			err = lea_read_part(ftl, first, end, ns->nr_parts, &ctx);
		}
		if (flush)
			ftl->stats.flushes++;
		ctx.latest_ns = max(ctx.latest_ns, ctx.ready_ns);
		if (err)
			break;
	}
	if (!err && drain) {
		ctx.ready_ns = xfer_done;
		err = lea_drain_namespace(ftls, ns->nr_parts, &ctx);
	}
	if (!err && drain && LEA_VERIFY_ON_FLUSH)
		err = lea_verify(ftls, ns->nr_parts);
	/* Release untouched admission reservations even on an error completion. */
	if (ctx.unused_reserved_buffer_bytes)
		buffer_release(wbuf, ctx.unused_reserved_buffer_bytes);
	if (ctx.release_bytes)
		schedule_internal_operation(req->sq_id, ctx.release_done_ns, wbuf, ctx.release_bytes);
	if (err) {
		/* Never retry a partially accepted command or erase an uncommitted source. */
		NVMEV_ERROR("HAFTL ns=%u opcode=%u failed: %d\n", ns->id, opcode, err);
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


const struct nvmev_ftl_ops nvmev_haftl_ops = {
	.name = "haftl",
	.init_namespace = lea_init_namespace,
	.remove_namespace = lea_remove_namespace,
	.proc_io_cmd = lea_proc_io,
	.max_internal_ops = 1,
};
