/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _NVMEVIRT_LEAFTL_H
#define _NVMEVIRT_LEAFTL_H

#ifndef LEAFTL_USER_TEST
#include "ssd.h"
#include "ftl.h"
#include <linux/list.h>
#endif

#define LEAFTL_FRAME_LPNS 256
#define LEA_PAGE_HEADER 16
#define LEA_SLOPE_SHIFT 16
#define RMAP_MAPPING (INVALID_LPN - 1)
#ifndef LEA_VERIFY_ON_FLUSH
#define LEA_VERIFY_ON_FLUSH 0
#endif

enum lea_kind { LEA_DATA, LEA_NR_KINDS };
enum lea_path { LEA_DATA_USER, LEA_DATA_GC };
enum lea_line_state { LEA_FREE, LEA_ACTIVE, LEA_FULL, LEA_VICTIM, LEA_GC_BUSY };

/* Fixed point slope, relative membership, and append order are the wire size model.
 * Linux retains the objects even when nonresident; no backend serialization. */
struct lea_segment {
	u64 origin;
	s64 slope;
	u32 start;
	u16 span, gamma;
	u32 level, reserved;
	u64 members[4];
};
static_assert(sizeof(struct lea_segment) == 64);

struct lea_ftl;
struct lea_group {
	struct lea_ftl *owner;
	u64 gid;
	struct ppa flash_ppa;
	void *base;
	/* Append log shares the TP payload after its compacted base. Its capacity
	 * follows the page size, independently from periodic request thresholds. */
	struct lea_segment *updates;
	struct list_head lru;
	/* Metadata availability is distinct from the referenced data programs. */
	u64 ready_ns, data_ready_ns;
	u64 requests_since_group_trigger;
	u32 base_count, nr_updates, mapped_count, pins;
	bool raw, resident, dirty;
};

static inline u32 lea_segment_count(const struct lea_group *g)
{
	/* Each mapped entry in a raw base counts as an exact singleton. */
	return g->base_count + g->nr_updates;
}

struct lea_cache {
	struct list_head lru;
	u64 resident_segments, peak_segments, limit;
};
struct lea_line {
	u32 id, used, vpc, ipc;
	enum lea_kind kind;
	enum lea_line_state state;
	size_t pos;
	struct list_head entry;
};
struct lea_wp { struct lea_line *line; u32 next; };
struct lea_pool {
	struct list_head free, full;
	pqueue_t *victim;
	u32 n_lines, n_free, n_full, n_victim;
};
struct lea_pending_group {
	struct ppa first;
	u64 ready_ns;
	u32 used, charged_bytes;
};
/* Physical simulator state, not part of the resident mapping-segment budget.
 * ready_ns is the last program (or erase/reuse) completion for this unit.
 * read_done_ns protects reads already submitted before a GC erase. */
struct lea_unit_timing { u64 ready_ns, read_done_ns; };
struct lea_gc_delta { u64 lpn; struct ppa old_ppa, new_ppa; };
struct lea_stats {
	u64 group_hit, group_miss, unallocated_miss, evict_clean, evict_dirty;
	u64 mapping_read, mapping_write, compactions, raw_compactions;
	u64 capacity_compactions, group_request_compactions;
	u64 partition_compaction_passes, partition_group_compactions;
	u64 plr_lookup, oob_verification;
	u64 data_gc_runs, data_gc_moved, mapping_gc_moved, reclaimed_pages;
	u64 data_read_bytes, data_program_bytes, gc_read_bytes, gc_program_bytes;
	u64 tp_program_bytes, padding_bytes;
	u64 host_read_bytes, host_write_bytes, flushes;
	u64 threshold_compactions;
};
struct lea_io_ctx {
	struct nvmev_request *req;
	struct nvmev_result *ret;
	u64 ready_ns, blocking_ns, latest_ns, release_done_ns;
	size_t release_bytes, unused_reserved_buffer_bytes;
};
struct lea_ftl {
	struct ssd *ssd;
	struct lea_cache *cache; /* One budget/LRU shared by all namespace partitions. */
	u32 partition_id, group_pages, tp_bytes, entries_per_tp, low_free;
	u64 logical_pages, n_tpages; /* One GMD slot and one Mapping Page per Group. */
	size_t model_log_group_base;
	u64 bytes_since_compaction;
	struct lea_group *groups;
	void *group_payload;
	struct ppa *points;
	void *encoded;
	struct lea_gc_delta *deltas;
	u32 nr_deltas;
	u64 *rmap;
	struct lea_unit_timing *unit_timing;
	struct lea_line *lines;
	struct lea_pool pool[LEA_NR_KINDS];
	struct lea_wp wp[2];
	struct lea_pending_group pending[2];
	/* Observation/Flush maxima; never used as the next request's start time. */
	u64 nand_latest_ns, gc_done_ns;
	bool data_gc_running, faulted;
	struct lea_stats stats;
};

extern const struct nvmev_ftl_ops nvmev_leaftl_ops;
void nvmev_leaftl_log_interval(u64 id, u64 end_ns);
void nvmev_leaftl_log_finish(void);
#endif
