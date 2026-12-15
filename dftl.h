/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _NVMEVIRT_DFTL_H
#define _NVMEVIRT_DFTL_H

#include <linux/list.h>
#include "ssd.h"
#include "ftl.h"

/* Percent of full L2P bytes; GTD, frames, payload, codec scratch and control. */
#define DFTL_LOW_FREE 2
/* Expensive, non-mutating consistency scan after Flush/FUA; off for benchmarks. */
#ifndef DFTL_VERIFY_ON_FLUSH
#define DFTL_VERIFY_ON_FLUSH 0
#endif

struct dftl_ftl;
/* Optional complete-TP mapping format; NULL retains the DFTL PPA array. */
struct dftl_mapping_codec {
	const char *name;
	u32 (*entries)(u32 bytes);
	int (*empty)(struct dftl_ftl *ftl, void *payload);
	int (*validate)(struct dftl_ftl *ftl, const void *payload);
	int (*lookup)(struct dftl_ftl *ftl, const void *payload, u32 index, struct ppa *p);
	int (*set)(struct dftl_ftl *ftl, void *payload, u32 index, struct ppa p);
};

enum dftl_kind { DFTL_DATA, DFTL_TRANS, DFTL_NR_KINDS };
enum dftl_path { DFTL_DATA_USER, DFTL_DATA_GC, DFTL_TRANS_USER, DFTL_TRANS_GC };
enum dftl_line_state { DFTL_FREE, DFTL_ACTIVE, DFTL_FULL, DFTL_VICTIM, DFTL_GC_BUSY };
enum dftl_tp_reason { DFTL_TP_HOST, DFTL_TP_EVICT, DFTL_TP_FLUSH, DFTL_TP_DATA_GC,
		      DFTL_TP_TRANS_GC, DFTL_NR_TP_REASONS };

struct dftl_cmt_page {
	u64 tpn;
	/* Opaque encoded TP when codec != NULL; raw PPA array otherwise. */
	struct ppa *entries;
	struct list_head lru;
	u32 pins;
	bool valid, dirty;
};

struct dftl_gtd_entry {
	struct ppa flash_ppa;
	struct dftl_cmt_page *cached;
};

struct dftl_line {
	u32 id, used, vpc, ipc;
	enum dftl_kind kind;
	enum dftl_line_state state;
	size_t pos;
	struct list_head entry;
};

/* next is an allocation-order offset: group -> channel -> LUN -> wordline. */
struct dftl_wp { struct dftl_line *line; u32 next; };
struct dftl_pool {
	struct list_head free, full;
	pqueue_t *victim;
	u32 n_lines, n_free, n_full, n_victim;
};

struct dftl_pending_group {
	struct ppa first;
	u64 ready_ns;
	u32 used, charged_bytes;
};

struct dftl_gc_delta { u64 lpn; struct ppa old_ppa, new_ppa; };

struct dftl_stats {
	u64 cmt_hit, cmt_miss, unallocated_miss, evict_clean, evict_dirty;
	u64 tp_read[DFTL_NR_TP_REASONS], tp_write[DFTL_NR_TP_REASONS];
	u64 data_gc_runs, trans_gc_runs, data_gc_moved, trans_gc_moved;
	u64 gc_update_batches, gc_update_tps, reclaimed_pages;
	u64 data_read_bytes, data_program_bytes, gc_read_bytes, gc_program_bytes;
	u64 tp_read_bytes, tp_program_bytes, padding_bytes;
	u64 host_read_bytes, host_write_bytes, flushes;
};

struct dftl_io_ctx {
	struct nvmev_request *req;
	struct nvmev_result *ret;
	u64 ready_ns, blocking_ns, latest_ns, release_done_ns;
	size_t release_bytes, unused_reserved_buffer_bytes;
};

struct dftl_ftl {
	const struct dftl_mapping_codec *codec;
	void *mapping_scratch;
	size_t scratch_bytes;
	/* Codec activity, independent from physical TP program byte counters. */
	u64 model_rebuilds, model_raw_fallbacks, model_encoded_bytes;
	struct ssd *ssd;
	u32 partition_id, trans_first, group_pages, tp_bytes, entries_per_tp;
	u64 logical_pages, n_tpages;
	u64 cache_entries;
	u32 cmt_capacity;
	struct dftl_gtd_entry *gtd;
	struct dftl_cmt_page *frames;
	void *cmt_payload;
	struct list_head lru;
	u64 *rmap;
	struct dftl_line *lines;
	struct dftl_pool pool[DFTL_NR_KINDS];
	struct dftl_wp wp[4];
	struct dftl_pending_group pending[2];
	u8 *meta_payload;
	u64 *meta_oob;
	u64 meta_slots, meta_bytes;
	struct ppa *tp_bounce, *trans_gc_bounce;
	struct dftl_gc_delta *deltas;
	u32 nr_deltas;
	u64 state_ready_ns;
	bool data_gc_running, trans_gc_running, faulted;
	struct dftl_stats stats;
};

int nvmev_demand_init_namespace(struct nvmev_ns *ns,
			       const struct nvmev_ftl_init_args *args,
			       const struct dftl_mapping_codec *codec);
void nvmev_demand_remove_namespace(struct nvmev_ns *ns);
bool nvmev_demand_proc_io(struct nvmev_ns *ns, struct nvmev_request *req,
			  struct nvmev_result *ret);

extern const struct nvmev_ftl_ops nvmev_dftl_ops;

#endif
