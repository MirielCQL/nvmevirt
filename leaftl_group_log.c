// SPDX-License-Identifier: GPL-2.0-only

#ifndef LEAFTL_USER_TEST
#include <linux/fs.h>
#include <linux/moduleparam.h>
#include <linux/sched/clock.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>

#include "nvmev.h"
#include "haftl.h"
#else
#include "leaftl.h"
#endif

#define LEA_LOG_HEADER_SIZE 256
#define LEA_LOG_ROW_SIZE 96

struct lea_log_segment {
	s64 slope;
	u32 start;
	u16 live;
	u8 span;
	u8 level : 7, approximate : 1;
};
static_assert(sizeof(struct lea_log_segment) == 16);
static_assert(LEAFTL_FRAME_LPNS <= 256);

struct lea_log_group {
	u64 gid;
	u32 nsid, part, nr_rows, mapped;
	bool resident;
};

static bool lea_log_mark_lpn(u64 *seen, u32 offset)
{
	u64 bit = BIT_ULL(offset % 64);
	u64 *word = &seen[offset / 64];
	bool live = !(*word & bit);

	*word |= bit;
	return live;
}

static int lea_log_copy_segment(struct lea_log_segment *row, const struct lea_segment *s,
				u64 *seen, u32 limit)
{
	u32 i;

	if (s->start >= limit || s->span >= limit - s->start ||
	    s->span >= LEAFTL_FRAME_LPNS || s->level > 1)
		return -EUCLEAN;
	*row = (struct lea_log_segment){
		.slope = s->slope, .start = s->start, .span = s->span,
		.level = s->level, .approximate = s->gamma != 0,
	};
	for (i = 0; i < ARRAY_SIZE(s->members); i++) {
		u64 bits = s->members[i];

		while (bits) {
			u32 offset = i * 64 + __builtin_ctzll(bits);

			if (offset > s->span)
				return -EUCLEAN;
			row->live += lea_log_mark_lpn(seen, s->start + offset);
			bits &= bits - 1;
		}
	}
	return 0;
}

/* Mirror lookup precedence using only Group metadata. Do not load, pin or
 * validate mappings via the I/O path: a snapshot must not change FTL state.
 */
static int lea_log_capture_group(const struct lea_group *g, struct lea_log_segment *rows,
				 u64 *seen)
{
	const struct lea_ftl *ftl = g->owner;
	u32 limit = min_t(u64, ftl->entries_per_tp,
			  ftl->logical_pages - g->gid * ftl->entries_per_tp);
	u32 i, raw_count = 0, mapped = 0;
	int err;

	memset(seen, 0, DIV_ROUND_UP_ULL(limit, 64) * sizeof(*seen));
	for (i = g->nr_updates; i; i--) {
		err = lea_log_copy_segment(rows, &g->updates[i - 1], seen, limit);
		if (err)
			return err;
		mapped += rows++->live;
	}
	if (g->raw) {
		const struct ppa *base = g->base;

		for (i = 0; i < limit; i++) {
			if (base[i].ppa == UNMAPPED_PPA)
				continue;
			if (++raw_count > g->base_count)
				return -EUCLEAN;
			*rows = (struct lea_log_segment){
				.start = i, .level = 1, .live = lea_log_mark_lpn(seen, i),
			};
			mapped += rows++->live;
		}
		if (raw_count != g->base_count)
			return -EUCLEAN;
	} else {
		const struct lea_segment *base = g->base;

		for (i = 0; i < g->base_count; i++) {
			err = lea_log_copy_segment(rows, &base[i], seen, limit);
			if (err)
				return err;
			mapped += rows++->live;
		}
	}
	return mapped == g->mapped_count ? 0 : -EUCLEAN;
}

static int lea_log_format(char *buf, size_t capacity, const struct lea_log_group *group,
			  const struct lea_log_segment *rows, u64 interval, u64 end_ns,
			  u64 capture_ns)
{
	size_t used;
	u32 i;
	int n;

	n = snprintf(buf, capacity,
		     "interval_id=%llu end_ns=%llu capture_ns=%llu nsid=%u part=%u gid=%llu\n"
		     "resident=%u\nsegments=%u\nvalid_lpns=%u\n",
		     interval, end_ns, capture_ns, group->nsid, group->part, group->gid,
		     group->resident, group->nr_rows, group->mapped);
	if (n < 0 || n >= capacity)
		return -EOVERFLOW;
	used = n;
	for (i = 0; i < group->nr_rows; i++) {
		const struct lea_log_segment *s = &rows[i];
		u64 magnitude = s->slope < 0 ? -(u64)s->slope : (u64)s->slope;
		u64 integer = magnitude >> LEA_SLOPE_SHIFT;
		u32 fraction = ((magnitude & ((1ULL << LEA_SLOPE_SHIFT) - 1)) * 1000000) >>
			       LEA_SLOPE_SHIFT;

		n = snprintf(buf + used, capacity - used,
			     "seg[%u], %u, %u, %u, %s%llu.%06u, %u, %s\n",
			     i + 1, s->level, s->start, s->start + s->span,
			     s->slope < 0 ? "-" : "", integer, fraction, s->live,
			     s->approximate ? "approximate" : "accurate");
		if (n < 0 || n >= capacity - used)
			return -EOVERFLOW;
		used += n;
	}
	return used;
}

#ifndef LEAFTL_USER_TEST
#define LEA_LOG_DIR "/home/miriel/myFiles/nvmevirt/result/group/"

struct lea_log_snapshot {
	u64 interval, end_ns, capture_ns;
	size_t nr_groups;
	u32 max_rows;
	struct lea_log_group *groups;
	struct lea_log_segment *rows;
};

/* One immutable snapshot is in flight. Only the dispatcher (then module
 * exit) submits work, and only the writer opens the Group files.
 */
static struct lea_log_snapshot *lea_log_pending;
static bool lea_log_started;
static bool lea_log_failed;
static unsigned long long lea_log_requested_interval = ULLONG_MAX;
static unsigned long long lea_log_completed_interval = ULLONG_MAX;

module_param_named(leaftl_group_snapshot_interval, lea_log_requested_interval, ullong, 0644);
MODULE_PARM_DESC(leaftl_group_snapshot_interval,
		 "Capture the next closed latency interval at or after this ID");
module_param_named(leaftl_group_snapshot_done, lea_log_completed_interval, ullong, 0444);
MODULE_PARM_DESC(leaftl_group_snapshot_done, "Most recent fully written LeaFTL Group snapshot ID");

static void lea_log_free(struct lea_log_snapshot *snapshot)
{
	if (!snapshot)
		return;
	kvfree(snapshot->rows);
	kvfree(snapshot->groups);
	kfree(snapshot);
}

static int lea_log_write_file(const char *path, const char *buf, int len)
{
	struct file *file;
	loff_t pos = 0;
	int flags = O_WRONLY | O_CREAT | O_NONBLOCK | O_NOFOLLOW;
	int done = 0, err = 0, close_err;

	flags |= lea_log_started ? O_APPEND : O_TRUNC;
	file = filp_open(path, flags, 0644);
	if (IS_ERR(file))
		return PTR_ERR(file);
	if (!S_ISREG(file_inode(file)->i_mode)) {
		err = -EINVAL;
		goto close;
	}
	while (done < len) {
		ssize_t n = kernel_write(file, buf + done, len - done, &pos);

		if (n <= 0) {
			err = n < 0 ? n : -EIO;
			break;
		}
		done += n;
	}
close:
	close_err = filp_close(file, NULL);
	return err ? err : close_err;
}

static void lea_log_write_snapshot(struct work_struct *work)
{
	struct lea_log_snapshot *snap = lea_log_pending;
	size_t capacity = LEA_LOG_HEADER_SIZE + (size_t)snap->max_rows * LEA_LOG_ROW_SIZE;
	const struct lea_log_segment *rows = snap->rows;
	char path[sizeof(LEA_LOG_DIR) + 32];
	char *buf = kvmalloc(capacity, GFP_KERNEL);
	size_t i;
	int err;

	if (!buf) {
		NVMEV_ERROR("LeaFTL Group log interval=%llu: output buffer allocation failed\n",
			    snap->interval);
		goto fail;
	}
	for (i = 0; i < snap->nr_groups; i++) {
		const struct lea_log_group *group = &snap->groups[i];
		int len = lea_log_format(buf, capacity, group, rows, snap->interval,
					 snap->end_ns, snap->capture_ns);

		snprintf(path, sizeof(path), LEA_LOG_DIR "group_%zu.txt", i + 1);
		err = len < 0 ? len : lea_log_write_file(path, buf, len);
		if (err) {
			NVMEV_ERROR("LeaFTL Group log interval=%llu path=%s failed: %d\n",
				    snap->interval, path, err);
			goto fail;
		}
		rows += group->nr_rows;
		cond_resched();
	}
	lea_log_started = true;
	WRITE_ONCE(lea_log_completed_interval, snap->interval);
	goto out;
fail:
	WRITE_ONCE(lea_log_failed, true);
out:
	kvfree(buf);
	lea_log_free(snap);
}

static DECLARE_WORK(lea_log_work, lea_log_write_snapshot);

static int lea_log_capture(struct lea_log_snapshot *snap)
{
	struct lea_log_group *group;
	struct lea_log_segment *rows;
	size_t nr_rows = 0;
	u32 n, p, max_lpn = 0;
	u64 *seen;
	int err = 0;

	for (n = 0; n < nvmev_vdev->nr_ns; n++) {
		const struct nvmev_ns *ns = &nvmev_vdev->ns[n];
		const struct lea_ftl *ftls = ns->ftls;

		if (!nvmev_ftl_uses_lea_groups(ns->ftl_ops))
			continue;
		for (p = 0; p < ns->nr_parts; p++) {
			u64 gid;

			if (check_add_overflow(snap->nr_groups, ftls[p].n_tpages, &snap->nr_groups))
				return -EOVERFLOW;
			max_lpn = max(max_lpn, ftls[p].entries_per_tp);
			for (gid = 0; gid < ftls[p].n_tpages; gid++) {
				u32 nr = lea_segment_count(&ftls[p].groups[gid]);

				if (check_add_overflow(nr_rows, nr, &nr_rows))
					return -EOVERFLOW;
				snap->max_rows = max(snap->max_rows, nr);
			}
		}
	}
	snap->groups = kvmalloc_array(snap->nr_groups, sizeof(*snap->groups), GFP_KERNEL);
	snap->rows = kvmalloc_array(max_t(size_t, 1, nr_rows), sizeof(*snap->rows), GFP_KERNEL);
	seen = kvcalloc(DIV_ROUND_UP_ULL(max_lpn, 64), sizeof(*seen), GFP_KERNEL);
	if (!snap->groups || !snap->rows || !seen) {
		err = -ENOMEM;
		goto out;
	}
	group = snap->groups;
	rows = snap->rows;
	for (n = 0; n < nvmev_vdev->nr_ns; n++) {
		const struct nvmev_ns *ns = &nvmev_vdev->ns[n];
		const struct lea_ftl *ftls = ns->ftls;

		if (!nvmev_ftl_uses_lea_groups(ns->ftl_ops))
			continue;
		for (p = 0; p < ns->nr_parts; p++) {
			u64 gid;

			for (gid = 0; gid < ftls[p].n_tpages; gid++) {
				const struct lea_group *g = &ftls[p].groups[gid];

				*group = (struct lea_log_group){
					.gid = gid, .nsid = ns->id + 1, .part = p,
					.nr_rows = lea_segment_count(g), .mapped = g->mapped_count,
					.resident = g->resident,
				};
				err = lea_log_capture_group(g, rows, seen);
				if (err) {
					NVMEV_ERROR("LeaFTL Group log nsid=%u part=%u gid=%llu\n",
						    group->nsid, group->part, gid);
					goto out;
				}
				rows += group->nr_rows;
				group++;
			}
		}
	}
out:
	kvfree(seen);
	return err;
}

void nvmev_leaftl_log_interval(u64 id, u64 end_ns)
{
	const u64 requested = READ_ONCE(lea_log_requested_interval);
	const bool requested_now = requested != ULLONG_MAX && id >= requested;
	struct lea_log_snapshot *snap;
	int err;

	if ((!LEAFTL_GROUP_LOG && !requested_now) || !nvmev_vdev->nr_ns ||
	    !nvmev_ftl_uses_lea_groups(nvmev_vdev->ns[0].ftl_ops))
		return;
	if (requested_now)
		cmpxchg(&lea_log_requested_interval, requested, ULLONG_MAX);

	/* Normally the writer has finished by the next interval. If it falls
	 * behind, wait for it so snapshots stay ordered and memory stays bounded.
	 */
	flush_work(&lea_log_work);
	if (READ_ONCE(lea_log_failed))
		return;
	snap = kzalloc(sizeof(*snap), GFP_KERNEL);
	if (!snap) {
		err = -ENOMEM;
		goto fail;
	}
	snap->interval = id;
	snap->end_ns = end_ns;
	snap->capture_ns = cpu_clock(nvmev_vdev->config.cpu_nr_dispatcher);
	err = lea_log_capture(snap);
	if (err)
		goto fail;
	lea_log_pending = snap;
	queue_work(system_unbound_wq, &lea_log_work);
	return;
fail:
	WRITE_ONCE(lea_log_failed, true);
	NVMEV_ERROR("LeaFTL Group log snapshot interval=%llu failed: %d\n", id, err);
	lea_log_free(snap);
}

void nvmev_leaftl_log_finish(void)
{
	flush_work(&lea_log_work);
}
#endif
