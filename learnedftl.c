/* SPDX-License-Identifier: GPL-2.0-only */
#ifdef LEARNEDFTL_USER_TEST
#include "tests/learnedftl_shim.h"
#else
#include <linux/hashtable.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/sort.h>
#include <linux/vmalloc.h>
#ifdef CONFIG_X86_64
#include <asm/fpu/api.h>
#include <asm/cpufeature.h>
#endif

#include "nvmev.h"
#include "ftl.h"
#include "ssd.h"
#include "nvmev_log.h"
#endif
#include "learnedftl_model.h"

#define LF_TP_ENTRIES 512U
#define LF_GROUP_PAGES (64U * LF_TP_ENTRIES)
/* The shared DRAM budget reserves at least 8192 theoretical 128-byte models. */
#define LF_MODEL_SLOTS 8192U
#define LF_MODEL_BYTES 128U
#define LF_TRANS U32_MAX
#define LF_FREE (U32_MAX - 1)
#define LF_HASH_BITS 14
#define LF_GC_LINES 5
#define LF_GC_LOW_FREE 10
#define LF_GC_LOG "/home/miriel/myFiles/nvmevirt/result/gc_learnedFTL.txt"
#define LF_GC_HEADER "nsid,partition,kind,group_id,reclaimed_lines,moved_pages,nand_reads,nand_writes,start_ns,end_ns,elapsed_ns"

struct lf_line {
	u32 owner, used, valid;
	u64 closed, erased;
	bool victim;
};

struct lf_wp {
	u32 line, pending;
	u64 ready, data_ready, bytes;
};

struct lf_tp {
	struct ppa flash;
	struct list_head lru, entries;
};

struct lf_entry {
	struct hlist_node hash;
	struct list_head link;
	struct ppa p;
	u64 lpn, ready;
	bool dirty, prefetched;
};

struct lf_stats {
	u64 host_read, host_write, read_bytes, write_bytes, flush;
	u64 read_hit, read_miss, write_hit, write_miss, unmapped, double_read;
	u64 attempts, model_hit, model_fail, prefetch, prefetch_hit;
	u64 clean_evict, dirty_evict, tp_read, tp_write, tp_program, tp_gc_read, tp_gc_move;
	u64 data_read, data_program, gc_read, gc_program, padding;
	u64 gc_batches, gc_lines, moved, trans_batches, trained, samples, correct;
	u64 reserve_gc;
};

struct lf_part {
	struct ssd ssd;
	u32 nsid, part, ntp, groups, free, reserve, q, cmt_capacity;
	u64 nlpn, sequence, latest, pending_bytes;
	struct lf_line *lines;
	struct lf_wp *wp, trans;
	struct ppa *map;
	u64 *reverse, *ready;
	u8 *eligible;
	struct lftl_model *model;
	struct lf_tp *tp;
	struct lf_entry *entries;
	struct hlist_head *hash;
	struct list_head lru, unused;
	struct lftl_move *moves;
	u32 move_cap;
	int prefetch_balance;
	bool selective, faulted;
	struct lf_stats stats;
	struct proc_dir_entry *proc;
};

struct lf_io {
	struct nvmev_result *ret;
	u64 start, blocking, latest, release_at;
	u32 reserved, release;
};

struct lf_gc {
	u64 reads, writes, start, end;
	u32 lines, moved;
};

static bool gc_log_open;
static int lf_gc(struct lf_part *f, u32 owner, struct lf_io *io, u64 *after);

static u64 lf_index(struct lf_part *f, struct ppa p)
{
	struct ssdparams *s = &f->ssd.sp;

	return p.g.ch * s->pgs_per_ch + p.g.lun * s->pgs_per_lun +
		p.g.blk * s->pgs_per_blk + p.g.pg;
}

static struct ppa lf_ppa(struct lf_part *f, u32 line, u32 offset, u32 q)
{
	struct ssdparams *s = &f->ssd.sp;
	u32 unit = offset / q;
	struct ppa p = { .ppa = 0 };

	p.g.blk = line;
	p.g.ch = unit % s->nchs;
	p.g.lun = unit / s->nchs % s->luns_per_ch;
	p.g.pg = unit / s->tt_luns * q + offset % q;
	return p;
}

static u64 lf_vppn(struct lf_part *f, struct ppa p)
{
	struct ssdparams *s = &f->ssd.sp;

	return p.g.blk * s->pgs_per_line +
		(p.g.pg / f->q * s->tt_luns + p.g.lun * s->nchs + p.g.ch) * f->q +
		p.g.pg % f->q;
}

static u64 lf_nand(struct lf_part *f, struct lf_io *io, struct ppa p, int cmd,
		   u32 bytes, u64 start, bool host_dma, struct lf_gc *gc)
{
	struct nand_cmd op = {
		.type = gc ? GC_IO : USER_IO, .cmd = cmd, .xfer_size = bytes,
		.stime = max_t(u64, start, 1), .interleave_pci_dma = host_dma,
		.ppa = &p, .latency = &io->ret->latency,
	};
	u64 done = ssd_advance_nand(&f->ssd, &op);

	f->latest = max(f->latest, done);
	io->latest = max(io->latest, done);
	if (gc) {
		gc->reads += cmd == NAND_READ;
		gc->writes += cmd == NAND_WRITE;
		gc->end = max(gc->end, done);
	}
	return done;
}

static void lf_mark(struct lf_part *f, struct ppa p, int state, u64 owner)
{
	struct nand_block *blk = get_blk(&f->ssd, &p);
	struct nand_page *pg = get_pg(&f->ssd, &p);
	struct lf_line *line = &f->lines[p.g.blk];

	if (pg->status == PG_VALID) {
		blk->vpc--;
		line->valid--;
	}
	if (state == PG_VALID) {
		blk->vpc++;
		line->valid++;
	} else {
		blk->ipc++;
	}
	pg->status = state;
	f->reverse[lf_index(f, p)] = owner;
}

static struct lf_wp *lf_wp(struct lf_part *f, u32 owner)
{
	return owner == LF_TRANS ? &f->trans : &f->wp[owner];
}

static u32 lf_line_pages(struct lf_part *f)
{
	return f->ssd.sp.pgs_per_line;
}

static int lf_alloc(struct lf_part *f, u32 owner, struct ppa *p)
{
	struct lf_wp *wp = lf_wp(f, owner);
	struct lf_line *line;
	u32 i;

	if (wp->line == LF_FREE || f->lines[wp->line].used == lf_line_pages(f)) {
		for (i = 0; i < f->ssd.sp.tt_lines; i++)
			if (f->lines[i].owner == LF_FREE)
				break;
		if (i == f->ssd.sp.tt_lines)
			return -ENOSPC;
		f->free--;
		f->lines[i].owner = owner;
		wp->line = i;
	}
	line = &f->lines[wp->line];
	*p = lf_ppa(f, wp->line, line->used, f->q);
	line->used += owner == LF_TRANS ? f->q : 1;
	if (line->used == lf_line_pages(f))
		line->closed = ++f->sequence;
	return 0;
}

static u32 lf_room(struct lf_part *f, u32 owner)
{
	u32 id = lf_wp(f, owner)->line;

	return id == LF_FREE ? 0 : lf_line_pages(f) - f->lines[id].used;
}

static int lf_space(struct lf_part *f, u32 owner, struct lf_io *io, u64 *start)
{
	u32 tries = 0;

	if (!lf_room(f, owner) && f->free > f->reserve && f->free < LF_GC_LOW_FREE) {
		int err = lf_gc(f, owner, io, start);

		if (err && err != -ENOSPC)
			return err;
	}
	while (!lf_room(f, owner) && f->free <= f->reserve) {
		int err;

		if (++tries > f->ssd.sp.tt_lines)
			return -ENOSPC;
		err = lf_gc(f, owner, io, start);
		if (err)
			return err;
		f->stats.reserve_gc++;
	}
	return 0;
}

static struct lf_entry *lf_lookup(struct lf_part *f, u64 lpn)
{
	struct lf_entry *e;

	hlist_for_each_entry(e, &f->hash[hash_64(lpn, LF_HASH_BITS)], hash)
		if (e->lpn == lpn)
			return e;
	return NULL;
}

static int lf_log_init(void)
{
	int err = nvmev_log_file_reset(LF_GC_LOG, LF_GC_HEADER);

	gc_log_open = !err;
	return err;
}

static void lf_log_gc(struct lf_part *f, u32 owner, const struct lf_gc *gc)
{
	int err;

	if (!gc_log_open && lf_log_init()) {
		NVMEV_ERROR("LearnedFTL could not initialize %s\n", LF_GC_LOG);
		return;
	}
	err = NVMEV_LOG_FILE(LF_GC_LOG, "%u,%u,%s,%lld,%u,%u,%llu,%llu,%llu,%llu,%llu",
		f->nsid + 1, f->part, owner == LF_TRANS ? "translation" : "data",
		owner == LF_TRANS ? -1LL : (long long)owner, gc->lines, gc->moved,
		gc->reads, gc->writes, gc->start, gc->end, gc->end - gc->start);

	if (err)
		NVMEV_ERROR("LearnedFTL GC log write failed: %d\n", err);
}

static int lf_seal(struct lf_part *f, u32 owner, struct lf_io *io, struct lf_gc *gc, u64 start)
{
	struct lf_wp *wp = &f->wp[owner];
	u32 used = wp->pending, end, k;
	struct ppa p;
	u64 done;

	if (!used)
		return 0;
	end = f->lines[wp->line].used - used;
	for (k = used; k < f->q; k++) {
		int err = lf_alloc(f, owner, &p);

		if (err)
			return err;
		lf_mark(f, p, PG_INVALID, INVALID_LPN);
	}
	p = lf_ppa(f, wp->line, end, f->q);
	done = lf_nand(f, io, p, NAND_WRITE, f->q * 4096, max(start, wp->ready), false, gc);
	if (!gc && wp->bytes) {
		ssd_record_buffered_program(&f->ssd, p, wp->data_ready, done);
		f->ssd.data_padding_bytes += (f->q - used) * 4096;
	}
	for (k = 0; k < f->q; k++) {
		p.g.pg = (p.g.pg / f->q) * f->q + k;
		f->ready[lf_index(f, p)] = done;
	}
	f->stats.padding += (f->q - used) * 4096;
	if (gc)
		f->stats.gc_program++;
	else
		f->stats.data_program++;
	io->release += wp->bytes;
	f->pending_bytes -= wp->bytes;
	if (wp->bytes)
		io->release_at = max(io->release_at, done);
	wp->pending = 0;
	wp->bytes = 0;
	wp->ready = 0;
	wp->data_ready = 0;
	return 0;
}

static int lf_seal_pending(struct lf_part *f, struct lf_io *io, u64 start, u64 *excess)
{
	u32 owner;

	for (owner = 0; *excess && owner < f->groups && f->pending_bytes; owner++) {
		u64 bytes = f->wp[owner].bytes;
		int err;

		if (!bytes)
			continue;
		err = lf_seal(f, owner, io, NULL, start);
		if (err)
			return err;
		*excess -= min(*excess, bytes);
	}
	return 0;
}

static int lf_seal_all_pending(struct lf_part *f, struct lf_io *io, u64 start)
{
	u64 bytes = f->pending_bytes;

	return lf_seal_pending(f, io, start, &bytes);
}

static int lf_append(struct lf_part *f, u32 owner, u64 lpn, u64 start,
		     struct lf_io *io, struct lf_gc *gc, struct ppa *p)
{
	struct lf_wp *wp = &f->wp[owner];
	int err = lf_alloc(f, owner, p);

	if (err)
		return err;
	lf_mark(f, *p, PG_VALID, lpn);
	wp->pending++;
	wp->ready = max3(wp->ready, start, f->lines[p->g.blk].erased);
	if (!gc) {
		wp->bytes += 4096;
		wp->data_ready = max(wp->data_ready, start);
		f->pending_bytes += 4096;
		io->reserved -= 4096;
	}
	return wp->pending == f->q ? lf_seal(f, owner, io, gc, start) : 0;
}

/* A 4 KiB TP occupies one physical program unit. The rest is padding. */
static int lf_program_tp(struct lf_part *f, u32 tpn, u64 start, struct lf_io *io,
			 struct lf_gc *gc)
{
	struct ppa p, pad;
	u64 done;
	u32 i;
	int err = lf_alloc(f, LF_TRANS, &p);

	if (err)
		return err;
	start = max(start, f->lines[p.g.blk].erased);
	done = lf_nand(f, io, p, NAND_WRITE, f->q * 4096, start, false, gc);
	lf_mark(f, p, PG_VALID, tpn);
	f->ready[lf_index(f, p)] = done;
	pad = p;
	for (i = 1; i < f->q; i++) {
		pad.g.pg++;
		lf_mark(f, pad, PG_INVALID, INVALID_LPN);
	}
	f->tp[tpn].flash = p;
	f->stats.tp_program++;
	return 0;
}

static int lf_move_cmp(const void *a, const void *b)
{
	const struct lftl_move *x = a, *y = b;

	return (x->index > y->index) - (x->index < y->index);
}

static void lf_train(struct lf_part *f, u32 n)
{
	u32 i = 0;

#ifdef CONFIG_X86_64
	while (i < n) {
		u32 t = f->moves[i].index / LF_TP_ENTRIES, j = i + 1, k;
		struct lftl_model *m = &f->model[t];

		while (j < n && f->moves[j].index / LF_TP_ENTRIES == t)
			j++;
		if (j - i > 30) {
			kernel_fpu_begin();
			lftl_fit(m, &f->moves[i], j - i, f->eligible);
			kernel_fpu_end();
			if (m->trained) {
				f->stats.trained++;
				f->stats.samples += j - i;
				for (k = 0; k < LFTL_SEGMENTS; k++)
					f->stats.correct += m->seg[k].correct;
			}
		}
		i = j;
	}
#else
	(void)i;
#endif
}

static bool lf_selectable(struct lf_part *f, u32 id)
{
	struct lf_line *l = &f->lines[id];

	return l->owner != LF_FREE && l->closed && !l->victim &&
			l->valid < lf_line_pages(f) / (l->owner == LF_TRANS ? f->q : 1) &&
		!lf_wp(f, l->owner)->pending;
}

/* Try closed lines from one owner, oldest first. All destinations are
 * reserved before copying and no allocation here can recursively run GC.
 */
static u32 lf_pick(struct lf_part *f, u32 owner, u32 requested, bool sparsest, u32 *ids)
{
	u32 n, i, valid = 0, slots = lf_line_pages(f), result = 0;
	u32 last_valid = 0;
	u64 last = 0;

	for (n = 0; n < LF_GC_LINES; n++) {
		u32 best = LF_FREE, best_score = U32_MAX;

		for (i = 0; i < f->ssd.sp.tt_lines; i++) {
			struct lf_line *l = &f->lines[i];
			u32 score = sparsest ? l->valid : 0;

			if (l->owner != owner || !lf_selectable(f, i) || score < last_valid ||
			    (score == last_valid && l->closed <= last))
				continue;
			if (score < best_score ||
			    (score == best_score && (best == LF_FREE ||
						     l->closed < f->lines[best].closed))) {
				best = i;
				best_score = score;
			}
		}
		if (best == LF_FREE)
			break;
		ids[n] = best;
		last = f->lines[best].closed;
		last_valid = best_score;
		valid += f->lines[best].valid;
		if (valid <= f->move_cap) {
			u32 need = owner == LF_TRANS ? valid * f->q : round_up(valid, f->q);
			u32 room = lf_room(f, owner);
			u32 new_lines = need > room ? DIV_ROUND_UP(need - room, slots) : 0;

			if (new_lines <= f->free &&
			    (new_lines < n + 1 ||
			     (owner == requested && new_lines == n + 1 &&
			      room + new_lines * slots > need)))
				result = n + 1;
		}
	}
	return result;
}

static void lf_erase(struct lf_part *f, struct lf_io *io, u32 id, u64 ready, struct lf_gc *gc)
{
	u32 offset;
	u64 done = ready;

	for (offset = 0; offset < f->ssd.sp.tt_luns; offset++) {
		struct ppa p = lf_ppa(f, id, offset, 1);
		struct nand_block *blk = get_blk(&f->ssd, &p);
		u32 pg;

		done = max(done, lf_nand(f, io, p, NAND_ERASE, 0, ready, false, gc));
		for (pg = 0; pg < blk->npgs; pg++) {
			p.g.pg = pg;
			blk->pg[pg].status = PG_FREE;
			f->reverse[lf_index(f, p)] = INVALID_LPN;
		}
		blk->vpc = 0;
		blk->ipc = 0;
		blk->erase_cnt++;
	}
	f->lines[id] = (struct lf_line){ .owner = LF_FREE, .erased = done };
	f->free++;
}

static int lf_gc(struct lf_part *f, u32 requested, struct lf_io *io, u64 *after)
{
	struct lf_gc gc = { .start = *after, .end = *after };
	u32 ids[LF_GC_LINES], slots = lf_line_pages(f), n = 0, i, j;
	u32 owner = requested, count = 0, q = f->q;
	u64 erase_ready, blocking_start, free_slots_before;
	struct nvmev_gc_event event;
	u64 samples_before = f->stats.samples;
	int err;

	/* Preserve the victim policy while making pending owners eligible at reserve pressure. */
	n = lf_pick(f, requested, requested, false, ids);
	/* Prefer a full batch for the requesting or translation owner. Under
	 * reserve pressure, a smaller batch can still guarantee progress.
	 */
	if (f->free > f->reserve && n < LF_GC_LINES)
		n = 0;
	if (!n && requested != LF_TRANS) {
		owner = LF_TRANS;
		n = lf_pick(f, owner, requested, false, ids);
		if (f->free > f->reserve && n < LF_GC_LINES)
			n = 0;
	}
	if (!n && f->free <= f->reserve) {
		err = lf_seal_all_pending(f, io, gc.start);
		if (err)
			return err;
		/* The oldest lines may leave no usable space after program-unit
		 * rounding. At reserve pressure, prefer lines with fewer live pages.
		 */
		owner = requested;
		n = lf_pick(f, owner, requested, true, ids);
		if (!n && requested != LF_TRANS) {
			owner = LF_TRANS;
			n = lf_pick(f, owner, requested, true, ids);
		}
		for (i = 0; !n && i < f->groups; i++)
			if (i != requested) {
				owner = i;
				n = lf_pick(f, owner, requested, true, ids);
			}
	}
	if (!n) {
		if (f->free <= f->reserve)
			NVMEV_ERROR("LearnedFTL GC stalled: ns=%u part=%u owner=%u free=%u reserve=%u\n",
				    f->nsid + 1, f->part, requested, f->free, f->reserve);
		return -ENOSPC;
	}

	nvmev_gc_begin(&event, f->part, owner == LF_TRANS ? GC_TRANSLATION : GC_DATA, gc.start);
	static_assert(LF_GC_LINES <= NVMEV_GC_MAX_VICTIMS, "GC victim log capacity");
	event.victims = n;
	memcpy(event.victim_ids, ids, n * sizeof(*ids));
	for (i = 0; i < n; i++)
		event.valid_bytes += (u64)f->lines[ids[i]].valid * 4096;
	blocking_start = max(io->blocking, gc.start);
	free_slots_before = (u64)f->free * slots + lf_room(f, owner);
	for (i = 0; i < n; i++) {
		f->lines[ids[i]].victim = true;
		for (j = 0; j < slots; j += q) {
			struct ppa p = lf_ppa(f, ids[i], j, q), first = p;
			u32 k, begin = count;
			u64 ready = gc.start, done;

			for (k = 0; k < q; k++) {
				u64 idx, logical;

				p.g.pg = first.g.pg + k;
				if (get_pg(&f->ssd, &p)->status != PG_VALID)
					continue;
				idx = lf_index(f, p);
				logical = f->reverse[idx];
				if (count >= f->move_cap ||
				    (owner == LF_TRANS ? logical >= f->ntp ||
				     f->tp[logical].flash.ppa != p.ppa :
				     logical >= f->nlpn || logical / LF_GROUP_PAGES != owner ||
				     f->map[logical].ppa != p.ppa)) {
					err = -EUCLEAN;
					goto finish;
				}
				ready = max(ready, f->ready[idx]);
				f->moves[count++] = (struct lftl_move){ .index = logical };
			}
			if (count == begin)
				continue;
			done = lf_nand(f, io, first, NAND_READ, (count - begin) * 4096,
				       ready, false, &gc);
			while (begin < count)
				f->moves[begin++].read_done = done;
		}
	}

	if (owner != LF_TRANS)
		sort(f->moves, count, sizeof(*f->moves), lf_move_cmp, NULL);
	for (i = 0; i < count; i++) {
		struct lftl_move *m = &f->moves[i];
		struct ppa p;

		if (owner == LF_TRANS) {
			err = lf_program_tp(f, m->index, m->read_done, io, &gc);
			if (err)
				goto finish;
			event.mapping_bytes += 4096;
		} else {
			struct lf_entry *e = lf_lookup(f, m->index);

			err = lf_append(f, owner, m->index, m->read_done, io, &gc, &p);
			if (err)
				goto finish;
			event.data_bytes += 4096;
			f->map[m->index] = p;
			m->vppn = lf_vppn(f, p);
			if (e)
				e->p = p;
		}
	}
	if (owner != LF_TRANS) {
		err = lf_seal(f, owner, io, &gc, gc.start);

		if (err)
			goto finish;
		lf_train(f, count);
		f->stats.gc_read += gc.reads;
	} else {
		f->stats.tp_gc_read += gc.reads;
		f->stats.tp_gc_move += count;
		f->stats.trans_batches++;
	}
	erase_ready = gc.end;
	for (i = 0; i < n; i++) {
		if (lf_wp(f, owner)->line == ids[i])
			lf_wp(f, owner)->line = LF_FREE;
		lf_erase(f, io, ids[i], erase_ready, &gc);
	}
	f->stats.gc_batches++;
	f->stats.gc_lines += n;
	f->stats.moved += count;
	gc.lines = n;
	gc.moved = count;
	*after = gc.end;
	io->blocking = max(io->blocking, gc.end);
	event.lines = n;
	lf_log_gc(f, owner, &gc);
	err = 0;
finish:
	event.net_bytes = ((s64)f->free * slots + lf_room(f, owner) - (s64)free_slots_before) * 4096;
	nvmev_gc_add(f->part, GC_TRAINING_SAMPLES, f->stats.samples - samples_before);
	nvmev_gc_end(&event, err, gc.end, max(io->blocking, blocking_start) - blocking_start);
	return err;
}

static u64 lf_read_tp(struct lf_part *f, struct lf_io *io, struct ppa p, u64 start)
{
	f->stats.tp_read++;
	return lf_nand(f, io, p, NAND_READ, 4096, max(start, f->ready[lf_index(f, p)]),
		       false, NULL);
}

static int lf_writeback(struct lf_part *f, struct lf_tp *t, struct lf_io *io, u64 *start)
{
	struct lf_entry *e;
	struct ppa old;
	u32 tpn = t - f->tp;
	int err;

	/* A dirty TP can reference data still in the current program unit. */
	err = lf_seal(f, tpn / (LF_GROUP_PAGES / LF_TP_ENTRIES), io, NULL, *start);
	if (err)
		return err;
	err = lf_space(f, LF_TRANS, io, start);
	if (err)
		return err;
	old = t->flash; /* GC may have moved it while reserving space. */
	if (old.ppa != UNMAPPED_PPA)
		*start = lf_read_tp(f, io, old, *start);
	list_for_each_entry(e, &t->entries, link) {
		if (e->dirty)
			*start = max(*start, f->ready[lf_index(f, e->p)]);
	}
	err = lf_program_tp(f, tpn, *start, io, NULL);
	if (err)
		return err;
	*start = f->ready[lf_index(f, t->flash)];
	io->blocking = max(io->blocking, *start);
	if (old.ppa != UNMAPPED_PPA)
		lf_mark(f, old, PG_INVALID, INVALID_LPN);
	list_for_each_entry(e, &t->entries, link)
		e->dirty = false;
	f->stats.tp_write++;
	return 0;
}

static int lf_insert(struct lf_part *f, struct lf_io *io, u64 lpn, u64 ready,
		     bool prefetch, struct lf_entry *protect, bool *removed, struct lf_entry **out)
{
	struct lf_tp *t = &f->tp[lpn / LF_TP_ENTRIES];
	struct lf_entry *e, *scan;

	*out = NULL;
	*removed = false;
	if (list_empty(&f->unused)) {
		struct lf_tp *cold = list_last_entry(&f->lru, struct lf_tp, lru);

		e = list_last_entry(&cold->entries, struct lf_entry, link);
		list_for_each_entry_reverse(scan, &cold->entries, link) {
			if (!scan->dirty) {
				e = scan;
				break;
			}
		}
		if (e == protect)
			return 0;
		if (e->dirty) {
			int err = lf_writeback(f, cold, io, &ready);

			if (err)
				return err;
			f->stats.dirty_evict++;
		} else {
			f->stats.clean_evict++;
		}
		hlist_del(&e->hash);
		list_del(&e->link);
		if (list_empty(&cold->entries)) {
			list_del_init(&cold->lru);
			*removed = true;
			if (--f->prefetch_balance == -3) {
				f->prefetch_balance = 0;
				f->selective = true;
			}
		}
	} else {
		e = list_first_entry(&f->unused, struct lf_entry, link);
		list_del(&e->link);
	}
	if (list_empty(&t->entries)) {
		list_add(&t->lru, &f->lru);
		if (++f->prefetch_balance == 3) {
			f->prefetch_balance = 0;
			f->selective = false;
		}
	}
	e->lpn = lpn;
	e->p = f->map[lpn];
	e->ready = ready;
	e->dirty = false;
	e->prefetched = prefetch;
	hlist_add_head(&e->hash, &f->hash[hash_64(lpn, LF_HASH_BITS)]);
	if (prefetch)
		list_add_tail(&e->link, &t->entries);
	else
		list_add(&e->link, &t->entries);
	*out = e;
	return 0;
}

static int lf_fetch(struct lf_part *f, struct lf_io *io, u64 lpn, u64 end,
		    u64 *ready, bool write, struct lf_entry **out)
{
	struct lf_tp *t = &f->tp[lpn / LF_TP_ENTRIES];
	u64 max_lpn = min_t(u64, f->nlpn, round_down(lpn, LF_TP_ENTRIES) + LF_TP_ENTRIES) - 1;
	u64 next = lpn + 1, pos, run = 0;
	bool removed, has_tp = t->flash.ppa != UNMAPPED_PPA;
	int err;

	err = lf_insert(f, io, lpn, *ready, false, NULL, &removed, out);
	if (err)
		return err;
	/* Victim writeback may have installed a new version of this TP. */
	if (has_tp || t->flash.ppa != UNMAPPED_PPA) {
		(*out)->ready = lf_read_tp(f, io, t->flash, (*out)->ready);
		*ready = (*out)->ready;
	} else {
		*ready = (*out)->ready;
		return 0;
	}
	if (removed)
		return 0;
	for (; next <= min(max_lpn, end); next++) {
		struct lf_entry *e;

		if (lf_lookup(f, next) || (!write && f->map[next].ppa == UNMAPPED_PPA))
			continue;
		err = lf_insert(f, io, next, *ready, true, *out, &removed, &e);
		if (err)
			return err;
		f->stats.prefetch += !!e;
		if (!e || removed)
			return 0;
	}
	if (!f->selective)
		return 0;
	for (pos = lpn; pos % LF_TP_ENTRIES && lf_lookup(f, pos - 1); pos--)
		run++;
	for (; next <= min(max_lpn, lpn + run); next++) {
		struct lf_entry *e;

		if (lf_lookup(f, next))
			continue;
		err = lf_insert(f, io, next, *ready, true, *out, &removed, &e);
		if (err)
			return err;
		f->stats.prefetch += !!e;
		if (!e || removed)
			break;
	}
	return 0;
}

static struct lf_entry *lf_hit(struct lf_part *f, u64 lpn)
{
	struct lf_entry *e = lf_lookup(f, lpn);
	struct lf_tp *t = &f->tp[lpn / LF_TP_ENTRIES];

	if (!list_empty(&t->entries))
		list_move(&t->lru, &f->lru);
	if (e) {
		list_move(&e->link, &t->entries);
		if (e->prefetched) {
			f->stats.prefetch_hit++;
			e->prefetched = false;
		}
	}
	return e;
}

static bool lf_model_hit(struct lf_part *f, u64 lpn, struct ppa p)
{
#ifdef CONFIG_X86_64
	const struct lftl_model *m = &f->model[lpn / LF_TP_ENTRIES];
	u64 predicted;
	bool ok;

	if (!f->eligible[lpn] || !m->trained)
		return false;
	f->stats.attempts++;
	nvmev_gc_add(f->part, GC_MODEL_ATTEMPTS, 1);
	kernel_fpu_begin();
	ok = lftl_predict(m, lpn, &predicted);
	kernel_fpu_end();
	ok = ok && p.ppa != UNMAPPED_PPA && predicted == lf_vppn(f, p);
	if (ok) {
		f->stats.model_hit++;
		nvmev_gc_add(f->part, GC_MODEL_HITS, 1);
	} else
		f->stats.model_fail++;
	return ok;
#else
	return false;
#endif
}

static bool lf_same_unit(struct lf_part *f, struct ppa a, struct ppa b)
{
	return a.h.blk_in_ssd == b.h.blk_in_ssd && a.g.pg / f->q == b.g.pg / f->q;
}

static bool lf_pending_ppa(struct lf_part *f, struct lf_wp *wp, struct ppa p)
{
	struct ppa first;

	if (!wp->pending)
		return false;
	first = lf_ppa(f, wp->line, f->lines[wp->line].used - wp->pending, f->q);
	return lf_same_unit(f, first, p);
}

static void lf_data_read(struct lf_part *f, struct lf_io *io, struct ppa p, u32 bytes, u64 ready)
{
	if (!bytes)
		return;
	io->blocking = max(io->blocking, lf_nand(f, io, p, NAND_READ, bytes, ready, true, NULL));
	f->stats.data_read++;
}

static int lf_read(struct lf_part *f, struct lf_io *io, u64 first, u64 last, u64 start)
{
	struct ppa prev = { .ppa = UNMAPPED_PPA };
	u32 bytes = 0;
	u64 group_ready = start, lpn;

	for (lpn = first; lpn <= last; lpn++) {
		struct lf_entry *e = lf_hit(f, lpn);
		struct ppa p = f->map[lpn];
		struct lf_wp *wp = lf_wp(f, lpn / LF_GROUP_PAGES);
		u64 ready = start, forward;
		bool pending;

		io->ret->read_hits.read_lpns++;
		/* Count eligibility before a failed prediction clears it. */
		io->ret->read_hits.dram_hits += e || f->eligible[lpn];
		if (e) {
			f->stats.read_hit++;
			nvmev_gc_add(f->part, GC_ENTRY_HITS, 1);
			ready = max(ready, e->ready);
		} else {
			f->stats.read_miss++;
			if (p.ppa != UNMAPPED_PPA && !lf_model_hit(f, lpn, p)) {
				int err;

				f->eligible[lpn] = 0;
				/* Cache eviction can run GC and invalidate a buffered PPA. */
				lf_data_read(f, io, prev, bytes, group_ready);
				bytes = 0;
				if (f->tp[lpn / LF_TP_ENTRIES].flash.ppa == UNMAPPED_PPA)
					return -EUCLEAN;
				err = lf_fetch(f, io, lpn, last, &ready, false, &e);
				if (err)
					return err;
				f->stats.double_read++;
				nvmev_gc_add(f->part, GC_FALLBACK_READS, 1);
				p = f->map[lpn];
			}
		}
		if (p.ppa == UNMAPPED_PPA) {
			f->stats.unmapped++;
			continue;
		}
		pending = lf_pending_ppa(f, wp, p);
		forward = ssd_buffer_read_start(&f->ssd, p, ready, pending ? wp->data_ready : 0);
		if (bytes && (forward || !lf_same_unit(f, p, prev))) {
			lf_data_read(f, io, prev, bytes, group_ready);
			bytes = 0;
		}
		if (forward) {
			u64 done = ssd_advance_buffer_read(&f->ssd, forward, &io->ret->latency);

			io->blocking = max(io->blocking, done);
			io->latest = max(io->latest, done);
			continue;
		}
		if (pending) {
			int err = lf_seal(f, lpn / LF_GROUP_PAGES, io, NULL, ready);

			if (err)
				return err;
		}
		ready = max(ready, f->ready[lf_index(f, p)]);
		if (!bytes) {
			prev = p;
			group_ready = ready;
		}
		bytes += 4096;
		group_ready = max(group_ready, ready);
	}
	lf_data_read(f, io, prev, bytes, group_ready);
	return 0;
}

static int lf_write(struct lf_part *f, struct lf_io *io, u64 first, u64 last, u64 start)
{
	u64 lpn;
	int err = 0;

	for (lpn = first; lpn <= last; lpn++) {
		struct lf_entry *e;
		struct ppa old, p;
		u64 ready = start;
		u32 owner = lpn / LF_GROUP_PAGES;

		e = lf_hit(f, lpn);
		if (e) {
			f->stats.write_hit++;
			ready = max(ready, e->ready);
		} else {
			f->stats.write_miss++;
			err = lf_fetch(f, io, lpn, last, &ready, true, &e);
			if (err)
				break;
		}
		err = lf_space(f, owner, io, &ready);
		if (err)
			break;
		old = f->map[lpn];
		err = lf_append(f, owner, lpn, ready, io, NULL, &p);
		if (err)
			break;
		f->map[lpn] = p;
		e->p = p;
		e->ready = ready;
		e->dirty = true;
		io->blocking = max(io->blocking, ready);
		if (old.ppa != UNMAPPED_PPA)
			lf_mark(f, old, PG_INVALID, INVALID_LPN);
	}
	return err;
}

static int lf_drain(struct lf_part *f, struct lf_io *io)
{
	struct lf_tp *t;
	int err = lf_seal_all_pending(f, io, io->start);

	if (err)
		return err;
	list_for_each_entry(t, &f->lru, lru) {
		struct lf_entry *e;

		list_for_each_entry(e, &t->entries, link) {
			if (e->dirty) {
				u64 ready = io->start;
				int err = lf_writeback(f, t, io, &ready);

				if (err)
					return err;
				break;
			}
		}
	}
	io->latest = max(io->latest, f->latest);
	return 0;
}

/* Sealed units have release work in flight. Unsealed units must always leave
 * room for a maximum-size write that straddles a mapping page boundary. */
static int lf_limit_pending(struct lf_part *parts, u32 nr_parts, struct lf_io *io, u64 start)
{
	u64 limit = parts[0].ssd.sp.write_buffer_size - ((PAGE_SIZE << MDTS) + 4096);
	u64 pending = 0, excess;
	u32 i;

	for (i = 0; i < nr_parts; i++)
		pending += parts[i].pending_bytes;
	if (pending <= limit)
		return 0;
	excess = pending - limit;
	for (i = 0; i < nr_parts && excess; i++) {
		int err = lf_seal_pending(&parts[i], io, start, &excess);

		if (err)
			return err;
	}
	return 0;
}

static bool lf_process(struct nvmev_ns *ns, struct nvmev_request *req, struct nvmev_result *ret)
{
	struct lf_part *parts = ns->ftls;
	struct buffer *buffer = parts[0].ssd.write_buffer;
	struct nvme_command *cmd = req->cmd;
	u8 op = cmd->common.opcode;
	bool host_write = op == nvme_cmd_write, flush = op == nvme_cmd_flush, drain;
	u64 first = 0, last = 0, bytes = 0, start = req->nsecs_start, slba = 0, nlb = 0;
	struct lf_io io = { .ret = ret, .start = start, .blocking = start, .latest = start };
	u32 i;
	int err = 0;

	if (!host_write && !flush && op != nvme_cmd_read) {
		ret->status = NVME_SC_INVALID_OPCODE;
		return true;
	}
	for (i = 0; i < ns->nr_parts; i++) {
		if (parts[i].faulted) {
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
		bytes = LBA_TO_BYTE(nlb);
		if (bytes > (PAGE_SIZE << MDTS)) {
			ret->status = NVME_SC_INVALID_FIELD;
			return true;
		}
		first = slba / (4096 / LBA_SIZE);
		last = (slba + nlb - 1) / (4096 / LBA_SIZE);
	}
	if (host_write) {
		u32 needed = (last - first + 1) * 4096;

		if (buffer_allocate(buffer, needed) != needed)
			return false;
		io.reserved = needed;
		io.blocking = start = ssd_advance_write_buffer(&parts[0].ssd, start, bytes, &ret->latency);
	} else if (!flush) {
		struct ssdparams *s = &parts[0].ssd.sp;

		start += bytes <= 4096ULL * ns->nr_parts ? s->fw_4kb_rd_lat : s->fw_rd_lat;
		io.blocking = start;
		nvmev_latency_span(&ret->latency, LAT_FIRMWARE, req->nsecs_start, start);
	}
	drain = flush || (host_write && ((le16_to_cpu(cmd->rw.control) & NVME_RW_FUA) ||
					!parts[0].ssd.sp.write_early_completion));
	for (i = 0; i < ns->nr_parts; i++) {
		struct lf_part *f = &parts[i];
		u32 n = ns->nr_parts;
		u64 begin = first + (i + n - first % n) % n;
		u64 lpn, part_bytes = 0;

		if (!flush && begin > last)
			continue;
		for (lpn = begin; !flush && lpn <= last; lpn += n) {
			u64 spp = 4096 / LBA_SIZE;

			part_bytes += LBA_TO_BYTE(min(slba + nlb, (lpn + 1) * spp) -
						  max(slba, lpn * spp));
		}
		if (host_write) {
			f->stats.host_write++;
			f->stats.write_bytes += part_bytes;
			err = lf_write(f, &io, begin / n, (last - (last + n - i) % n) / n, start);
		} else if (!flush) {
			f->stats.host_read++;
			f->stats.read_bytes += part_bytes;
			err = lf_read(f, &io, begin / n, (last - (last + n - i) % n) / n, start);
		} else {
			f->stats.flush++;
		}
		if (!err && drain)
			err = lf_drain(f, &io);
		if (err)
			break;
	}
	if (!err && host_write && !drain)
		err = lf_limit_pending(parts, ns->nr_parts, &io, start);
	if (err) {
		/* Already accepted data still owns buffer bytes. Submit its tails
		 * before faulting the namespace, so scheduled releases stay balanced. */
		for (i = 0; i < ns->nr_parts; i++) {
			int seal_err = lf_seal_all_pending(&parts[i], &io, start);

			if (seal_err)
				NVMEV_ERROR("LearnedFTL could not seal failed request: %d\n", seal_err);
		}
	}
	if (io.reserved)
		buffer_release(buffer, io.reserved);
	if (io.release)
		schedule_internal_operation(req->sq_id, io.release_at, buffer, io.release);
	if (err) {
		for (i = 0; i < ns->nr_parts; i++)
			parts[i].faulted = true;
		NVMEV_ERROR("LearnedFTL ns=%u opcode=%u failed: %d\n", ns->id + 1, op, err);
	}
	ret->status = err ? NVME_SC_INTERNAL : NVME_SC_SUCCESS;
	ret->nsecs_target = drain || err ? max(io.latest, io.blocking) : io.blocking;
	if (flush)
		nvmev_latency_span(&ret->latency, LAT_FLUSH_WAIT, req->nsecs_start, ret->nsecs_target);
	return true;
}

static int lf_stats_show(struct seq_file *m, void *unused)
{
	struct lf_part *f = m->private;
	struct lf_stats *s = &f->stats;

	seq_printf(m, "nsid=%u part=%u logical_pages=%llu tps=%u groups=%u cmt=%u\n",
		   f->nsid + 1, f->part, f->nlpn, f->ntp, f->groups, f->cmt_capacity);
	seq_printf(m, "mapping_bytes=%llu oracle_bytes=%llu working_bytes=%llu\n",
		   (u64)f->cmt_capacity * sizeof(*f->entries) +
		   (1ULL << LF_HASH_BITS) * sizeof(*f->hash) + f->nlpn +
		   (u64)f->ntp * (sizeof(*f->tp) + sizeof(*f->model)) +
		   (u64)f->groups * sizeof(*f->wp) +
		   (u64)f->ssd.sp.tt_lines * sizeof(*f->lines),
		   f->nlpn * sizeof(*f->map) + (u64)f->ssd.sp.tt_pgs *
		   (sizeof(*f->reverse) + sizeof(struct nand_page)),
		   (u64)f->move_cap * sizeof(*f->moves) +
		   (u64)f->ssd.sp.tt_pgs * sizeof(*f->ready));
#define LF_STAT(field) seq_printf(m, #field "=%llu\n", READ_ONCE(s->field))
	LF_STAT(host_read); LF_STAT(host_write); LF_STAT(read_bytes); LF_STAT(write_bytes);
	LF_STAT(flush); LF_STAT(read_hit); LF_STAT(read_miss); LF_STAT(write_hit);
	LF_STAT(write_miss); LF_STAT(unmapped); LF_STAT(double_read);
	LF_STAT(attempts); LF_STAT(model_hit); LF_STAT(model_fail); LF_STAT(prefetch);
	LF_STAT(prefetch_hit); LF_STAT(clean_evict); LF_STAT(dirty_evict);
	LF_STAT(tp_read); LF_STAT(tp_write); LF_STAT(tp_program);
	LF_STAT(tp_gc_read); LF_STAT(tp_gc_move);
	LF_STAT(data_read); LF_STAT(data_program); LF_STAT(gc_read); LF_STAT(gc_program);
	LF_STAT(padding); LF_STAT(gc_batches); LF_STAT(gc_lines); LF_STAT(moved);
	LF_STAT(trans_batches); LF_STAT(trained); LF_STAT(samples); LF_STAT(correct);
	LF_STAT(reserve_gc);
#undef LF_STAT
	return 0;
}

static void lf_remove_parts(struct lf_part *parts, u32 count)
{
	u32 i;

	for (i = 1; i < count; i++) {
		if (parts[i].ssd.pcie == parts[0].ssd.pcie)
			parts[i].ssd.pcie = NULL;
		if (parts[i].ssd.write_buffer == parts[0].ssd.write_buffer)
			parts[i].ssd.write_buffer = NULL;
	}
	for (i = 0; i < count; i++) {
		struct lf_part *f = &parts[i];

		proc_remove(f->proc);
		kvfree(f->hash);
		kvfree(f->entries);
		kvfree(f->moves);
		kvfree(f->model);
		kvfree(f->eligible);
		kvfree(f->map);
		kvfree(f->reverse);
		kvfree(f->ready);
		kvfree(f->tp);
		kvfree(f->wp);
		kvfree(f->lines);
		ssd_remove(&f->ssd);
	}
	kvfree(parts);
}

static void lf_remove(struct nvmev_ns *ns)
{
	struct lf_part *parts = ns->ftls;
	u32 i;

	for (i = 0; i < ns->nr_parts; i++) {
		struct lf_stats *s = &parts[i].stats;

		NVMEV_INFO("LearnedFTL ns=%u part=%u read_hit=%llu read_miss=%llu model_hit=%llu double_read=%llu gc_batches=%llu gc_lines=%llu trained=%llu\n",
			   ns->id + 1, i, s->read_hit, s->read_miss, s->model_hit,
			   s->double_read, s->gc_batches, s->gc_lines, s->trained);
	}
	lf_remove_parts(parts, ns->nr_parts);
}

static int lf_layout(struct lf_part *f, const struct ssdparams *s, u64 lpns,
		     u64 cache_entries, u32 model_slots)
{
	u64 full = lpns / LF_GROUP_PAGES, tail = lpns % LF_GROUP_PAGES;
	u64 slots = s->pgs_per_line, data, meta, model_entries;

	if (!lpns || !slots || !s->pgs_per_oneshotpg || lpns > U32_MAX ||
	    slots > U32_MAX / LF_GC_LINES)
		return -EINVAL;
	f->nlpn = lpns;
	f->ntp = DIV_ROUND_UP_ULL(lpns, LF_TP_ENTRIES);
	model_entries = (u64)max(f->ntp, model_slots) *
			(LF_MODEL_BYTES / NVMEV_FTL_CACHE_ENTRY_BYTES);
	if (cache_entries <= model_entries) {
		NVMEV_ERROR("LearnedFTL part=%u DRAM budget has no CMT space after reserving models\n",
			    f->part);
		return -ENOSPC;
	}
	f->cmt_capacity = min(lpns, cache_entries - model_entries);
	f->groups = full + !!tail;
	f->q = s->pgs_per_oneshotpg;
	f->move_cap = min_t(u64, max_t(u32, LF_GROUP_PAGES, f->ntp), slots * LF_GC_LINES);
	/* A batch can reserve at most one destination per victim. Leave distinct
	 * headroom for metadata and original low-watermark behavior.
	 */
	f->reserve = LF_GC_LINES + 1;
	data = full * DIV_ROUND_UP_ULL(LF_GROUP_PAGES, slots) +
		DIV_ROUND_UP_ULL(tail, slots);
	meta = DIV_ROUND_UP_ULL((u64)f->ntp * f->q, slots);
	if (data + f->groups + meta + 1 + f->reserve >= s->tt_lines) {
		NVMEV_ERROR("LearnedFTL part=%u needs data=%llu active=%u metadata=%llu reserve=%u of %lu lines\n",
			    f->part, data, f->groups, meta + 1, f->reserve, s->tt_lines);
		return -ENOSPC;
	}
	return 0;
}

static int lf_init_part(struct lf_part *f)
{
	struct ssdparams *s = &f->ssd.sp;
	u32 i;

	f->lines = kvcalloc(s->tt_lines, sizeof(*f->lines), GFP_KERNEL);
	f->wp = kvcalloc(f->groups, sizeof(*f->wp), GFP_KERNEL);
	f->tp = kvcalloc(f->ntp, sizeof(*f->tp), GFP_KERNEL);
	f->map = kvmalloc_array(f->nlpn, sizeof(*f->map), GFP_KERNEL);
	f->reverse = kvmalloc_array(s->tt_pgs, sizeof(*f->reverse), GFP_KERNEL);
	f->ready = kvcalloc(s->tt_pgs, sizeof(*f->ready), GFP_KERNEL);
	f->eligible = kvcalloc(f->nlpn, sizeof(*f->eligible), GFP_KERNEL);
	f->model = kvcalloc(f->ntp, sizeof(*f->model), GFP_KERNEL);
	f->moves = kvmalloc_array(f->move_cap, sizeof(*f->moves), GFP_KERNEL);
	f->entries = kvcalloc(f->cmt_capacity, sizeof(*f->entries), GFP_KERNEL);
	f->hash = kvcalloc(1U << LF_HASH_BITS, sizeof(*f->hash), GFP_KERNEL);
	if (!f->lines || !f->wp || !f->tp || !f->map || !f->reverse || !f->ready ||
	    !f->eligible || !f->model || !f->moves || !f->entries || !f->hash)
		return -ENOMEM;
	INIT_LIST_HEAD(&f->lru);
	INIT_LIST_HEAD(&f->unused);
	for (i = 0; i < f->cmt_capacity; i++)
		list_add_tail(&f->entries[i].link, &f->unused);
	for (i = 0; i < s->tt_lines; i++)
		f->lines[i].owner = LF_FREE;
	f->free = s->tt_lines;
	for (i = 0; i < f->groups; i++)
		f->wp[i].line = LF_FREE;
	f->trans.line = LF_FREE;
	for (i = 0; i < f->ntp; i++) {
		f->tp[i].flash.ppa = UNMAPPED_PPA;
		INIT_LIST_HEAD(&f->tp[i].lru);
		INIT_LIST_HEAD(&f->tp[i].entries);
	}
	memset(f->map, 0xff, array_size(f->nlpn, sizeof(*f->map)));
	memset(f->reverse, 0xff, array_size(s->tt_pgs, sizeof(*f->reverse)));
	f->selective = true;
	return 0;
}

static int lf_init(struct nvmev_ns *ns, const struct nvmev_ftl_init_args *args)
{
	struct ssdparams sp;
	struct lf_part *parts;
	u64 size, lpns, cache_entries;
	u32 i, count = SSD_PARTITIONS;
	int err;

#ifdef CONFIG_X86_64
	if (!boot_cpu_has(X86_FEATURE_XMM2))
		return -EOPNOTSUPP;
#else
	return -EOPNOTSUPP;
#endif
	err = ssd_init_params(&sp, args->physical_size, count);
	if (err)
		return err;
	if (!is_power_of_2(sp.pgs_per_oneshotpg) ||
	    sp.pgs_per_oneshotpg != sp.pgs_per_flashpg ||
	    sp.pgs_per_line % sp.pgs_per_oneshotpg ||
	    sp.write_buffer_size < (PAGE_SIZE << MDTS) + 4096)
		return -EINVAL;
	size = div64_u64(args->physical_size * 100, 100ULL + LEARNEDFTL_OP_PERCENT);
	lpns = DIV_ROUND_UP_ULL(BYTE_TO_LBA(size), 4096 / LBA_SIZE);
	cache_entries = nvmev_ftl_cache_entries(args->physical_size);
	parts = kvcalloc(count, sizeof(*parts), GFP_KERNEL);
	if (!parts)
		return -ENOMEM;
	for (i = 0; i < count; i++) {
		parts[i].nsid = args->id;
		parts[i].part = i;
		err = lf_layout(&parts[i], &sp, lpns / count + (i < lpns % count),
				cache_entries / count + (i < cache_entries % count),
				LF_MODEL_SLOTS / count + (i < LF_MODEL_SLOTS % count));
		if (err)
			goto fail;
	}
	for (i = 0; i < count; i++) {
		struct lf_part *f = &parts[i];
		char name[48];

		err = ssd_init(&f->ssd, &sp, args->cpu_nr_dispatcher);
		if (err)
			goto fail;
		if (i) {
			kfree(f->ssd.pcie->perf_model);
			kfree(f->ssd.pcie);
			kfree(f->ssd.write_buffer);
			f->ssd.pcie = parts[0].ssd.pcie;
			f->ssd.write_buffer = parts[0].ssd.write_buffer;
		}
		err = lf_init_part(f);
		if (err)
			goto fail;
		snprintf(name, sizeof(name), "learnedftl_ns%u_part%u", args->id + 1, i);
		f->proc = proc_create_single_data(name, 0444, nvmev_vdev->proc_root,
						  lf_stats_show, f);
		if (!f->proc) {
			err = -ENOMEM;
			goto fail;
		}
		NVMEV_INFO("LearnedFTL ns=%u part=%u LPN=%llu TP=%u Group=%u CMT=%u OP=%u unit=%u\n",
			   args->id + 1, i, f->nlpn, f->ntp, f->groups,
			   f->cmt_capacity, LEARNEDFTL_OP_PERCENT, f->q * 4096);
	}
	if (!gc_log_open) {
		err = lf_log_init();
		if (err)
			NVMEV_ERROR("LearnedFTL GC log initialization failed: %d\n", err);
	}
	ns->id = args->id;
	ns->size = size;
	ns->mapped = args->mapped_addr;
	ns->nr_parts = count;
	ns->csi = NVME_CSI_NVM;
	ns->ftls = parts;
	return 0;
fail:
	lf_remove_parts(parts, count);
	return err;
}

const struct nvmev_ftl_ops nvmev_learnedftl_ops = {
	.name = "learnedftl",
	.init_namespace = lf_init,
	.remove_namespace = lf_remove,
	.proc_io_cmd = lf_process,
	.max_internal_ops = 1,
};
