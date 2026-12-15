// SPDX-License-Identifier: GPL-2.0-only

#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/sched/clock.h>
#include <linux/spinlock.h>
#include <linux/vmalloc.h>

#include "nvmev.h"
#include "nvmev_log.h"
#include "dftl.h"
#include "haftl.h"

/* Kernel threads cannot resolve paths relative to the source tree. */
#define LATENCY_LOG_DIR "/home/miriel/myFiles/nvmevirt/result/"
#define LATENCY_PENDING_RECORDS 64
#define CACHE_HIT_LOG_PATH LATENCY_LOG_DIR "cachehit.txt"
#define DFTL_FLASH_HIT_LOG_PATH LATENCY_LOG_DIR "dftl_flash_cachehit.txt"
#define MODEL_HIT_LOG_PATH LATENCY_LOG_DIR "modelhit.txt"
/* nsid, partition, gid and two u64 counters, including punctuation and LF. */
#define MODEL_HIT_LINE_SIZE 100
/* u64 averages and counts, an id, separators, prefix, and terminating NUL. */
#define LATENCY_LINE_SIZE (32 + (LAT_NR_COMPONENTS + LAT_NR_COUNTERS + 1) * 22)

static_assert(LATENCY_INTERVAL_NS > 0);
static_assert(LATENCY_INTERVAL_NS <= U64_MAX);
static_assert(LATENCY_LINE_SIZE < NVMEV_LOG_LINE_MAX);

enum latency_group {
	LATENCY_ALL,
	LATENCY_HOST_READ,
	LATENCY_HOST_WRITE,
	LATENCY_NR_GROUPS,
};

struct latency_totals {
	u64 count;
	u64 sums[LAT_NR_COMPONENTS];
	u64 counts[LAT_NR_COUNTERS];
};

struct model_hit_totals {
	u64 read_lpns;
	u64 hits;
};

struct latency_interval {
	struct nvmev_gc_interval gc;
	u64 id;
	u64 start_ns;
	u64 end_ns;
	struct latency_totals totals[LATENCY_NR_GROUPS];
	u64 read_lpns;
	u64 dram_hits;
	u64 flash_data_reads;
	u64 flash_data_mapping_hits;
	struct model_hit_totals *model;
};

struct latency_log {
	const char *path;
	bool initialized;
	bool failed;
};

/* File state has a single owner: the dispatcher, then module exit. */
static struct latency_log latency_logs[LATENCY_NR_GROUPS] = {
	[LATENCY_ALL] = { .path = LATENCY_LOG_DIR "itvlatency.txt" },
	[LATENCY_HOST_READ] = { .path = LATENCY_LOG_DIR "itvlatency_read.txt" },
	[LATENCY_HOST_WRITE] = { .path = LATENCY_LOG_DIR "ivlatency_write.txt" },
};

static DEFINE_SPINLOCK(latency_lock);
static struct latency_interval active;
static struct latency_interval pending[LATENCY_PENDING_RECORDS];
static unsigned int pending_head;
static unsigned int pending_count;
static bool started;
static const char *stop_reason;
static bool stop_reported;

static bool cache_hit_log_failed;
static bool dftl_flash_hit_log_enabled;
static bool model_hit_log_failed;
static size_t nr_model_groups;
static struct model_hit_totals *model_buffers;
/* One buffer is reserved for the dispatcher while it writes a closed interval. */
static struct model_hit_totals *model_spare;
static char *model_output;
static size_t model_output_capacity;

void nvmev_latency_init(void)
{
	u32 n, p, i;
	int err;

	nvmev_gc_init();
	err = nvmev_log_file_clear(CACHE_HIT_LOG_PATH);
	if (err) {
		cache_hit_log_failed = true;
		NVMEV_ERROR("Cache hit log initialization failed: %d\n", err);
	}

	for (n = 0; n < nvmev_vdev->nr_ns; n++) {
		const struct nvmev_ns *ns = &nvmev_vdev->ns[n];
		struct lea_ftl *ftls = ns->ftls;

		dftl_flash_hit_log_enabled |= ns->ftl_ops == &nvmev_dftl_ops;
		if (!nvmev_ftl_uses_lea_groups(ns->ftl_ops))
			continue;
		for (p = 0; p < ns->nr_parts; p++) {
			ftls[p].model_log_group_base = nr_model_groups;
			if (check_add_overflow(nr_model_groups, ftls[p].n_tpages, &nr_model_groups)) {
				err = -EOVERFLOW;
				goto model_error;
			}
		}
	}
	if (dftl_flash_hit_log_enabled) {
		err = nvmev_log_file_clear(DFTL_FLASH_HIT_LOG_PATH);
		if (err) {
			dftl_flash_hit_log_enabled = false;
			NVMEV_ERROR("DFTL flash cache hit log initialization failed: %d\n", err);
		}
	}
	if (!nr_model_groups)
		return;

	err = nvmev_log_file_clear(MODEL_HIT_LOG_PATH);
	if (err)
		goto model_error;

	if (check_mul_overflow(nr_model_groups, (size_t)MODEL_HIT_LINE_SIZE,
			       &model_output_capacity) ||
	    check_add_overflow(model_output_capacity, (size_t)22, &model_output_capacity)) {
		err = -EOVERFLOW;
		goto model_error;
	}
	/* Allocate storage before I/O starts so closing an interval only swaps pointers. */
	model_buffers = kvcalloc(nr_model_groups,
				 (LATENCY_PENDING_RECORDS + 2) * sizeof(*model_buffers),
				 GFP_KERNEL);
	model_output = kvmalloc(model_output_capacity, GFP_KERNEL);
	if (!model_buffers || !model_output) {
		err = -ENOMEM;
		goto model_error;
	}
	for (i = 0; i < LATENCY_PENDING_RECORDS; i++)
		pending[i].model = model_buffers + i * nr_model_groups;
	active.model = model_buffers + LATENCY_PENDING_RECORDS * nr_model_groups;
	model_spare = active.model + nr_model_groups;
	return;

model_error:
	nvmev_latency_cleanup();
	NVMEV_ERROR("LeaFTL model hit log initialization failed: %d\n", err);
}

void nvmev_latency_cleanup(void)
{
	unsigned int i;

	nvmev_gc_free(&active.gc.details);
	for (i = 0; i < LATENCY_PENDING_RECORDS; i++)
		nvmev_gc_free(&pending[i].gc.details);
	kvfree(model_output);
	kvfree(model_buffers);
	model_output = NULL;
	model_buffers = NULL;
}

/* Called with latency_lock held. Never let a counter wrap or reset an id. */
static void latency_stop(const char *reason)
{
	if (!stop_reason)
		stop_reason = reason;
}

void nvmev_latency_begin(u64 start_ns)
{
	unsigned long flags;

	spin_lock_irqsave(&latency_lock, flags);
	if (!started && !stop_reason) {
		active.start_ns = start_ns;
		started = true;
	}
	spin_unlock_irqrestore(&latency_lock, flags);
}

static void latency_add_sample(struct latency_totals *totals,
			       const struct nvmev_latency_sample *sample)
{
	int i;

	for (i = 0; i < LAT_NR_COMPONENTS; i++)
		totals->sums[i] += sample->ns[i];
	for (i = 0; i < LAT_NR_COUNTERS; i++)
		totals->counts[i] += sample->counts[i];
	totals->count++;
}

static void latency_add_model_hits(const struct nvmev_read_hits *hits)
{
	const struct nvmev_ns *ns = &nvmev_vdev->ns[hits->ns_index];
	const struct lea_ftl *ftls = ns->ftls;
	u32 i;

	for (i = 0; i < hits->read_lpns; i++) {
		u32 part;
		u64 local = div_u64_rem(hits->first_lpn + i, ns->nr_parts, &part);
		const struct lea_ftl *ftl = &ftls[part];
		u64 gid = div_u64(local, ftl->entries_per_tp);
		struct model_hit_totals *group = &active.model[ftl->model_log_group_base + gid];

		group->read_lpns++;
		group->hits += nvmev_model_hit_test(hits, i);
	}
}

void nvmev_latency_complete(struct nvmev_io_work *work)
{
	struct nvmev_latency_sample *sample = &work->latency;
	const struct nvmev_read_hits *hits = &work->read_hits;
	struct latency_totals *all = &active.totals[LATENCY_ALL];
	unsigned long flags;
	u64 completion;
	u64 sum;
	u64 read_lpns, dram_hits, flash_data_reads, flash_data_mapping_hits;
	unsigned int slot;
	int i;

	if (work->is_internal)
		return;

	spin_lock_irqsave(&latency_lock, flags);
	/* Sample under the lock so concurrent workers cannot reorder timestamps. */
	completion = cpu_clock(nvmev_vdev->config.cpu_nr_dispatcher);
	work->nsecs_cq_filled = completion;
	if (stop_reason)
		goto out;
	if (!started || !work->latency_worker_started ||
	    work->nsecs_enqueue < work->nsecs_start ||
	    work->nsecs_copy_start < work->nsecs_enqueue ||
	    work->nsecs_copy_done < work->nsecs_copy_start ||
	    completion < work->nsecs_copy_done || completion < active.start_ns ||
	    (all->count && completion < active.end_ns)) {
		latency_stop("invalid or regressing request timestamps");
		goto out;
	}

	nvmev_latency_span(sample, LAT_TOTAL, work->nsecs_start, completion);
	nvmev_latency_span(sample, LAT_DISPATCH, work->nsecs_start, work->nsecs_enqueue);
	nvmev_latency_span(sample, LAT_WORKER_QUEUE, work->nsecs_enqueue,
			   work->nsecs_copy_start);
	nvmev_latency_span(sample, LAT_COPY, work->nsecs_copy_start, work->nsecs_copy_done);
	nvmev_latency_span(sample, LAT_COMPLETION_WAIT, work->nsecs_copy_done, completion);
	if (sample->invalid) {
		latency_stop("request statistics overflow or invalid model timestamps");
		goto out;
	}

	/* The triggering request belongs wholly to the next interval. No empty rows. */
	if (all->count && completion - active.start_ns > LATENCY_INTERVAL_NS) {
		struct model_hit_totals *next_model;

		if (pending_count == LATENCY_PENDING_RECORDS) {
			latency_stop("pending interval queue is full");
			goto out;
		}
		slot = (pending_head + pending_count) % LATENCY_PENDING_RECORDS;
		next_model = pending[slot].model;
		pending[slot] = active; /* end_ns is the previous request's completion. */
		memset(&active.gc, 0, sizeof(active.gc));
		active.model = next_model;
		pending_count++;
		if (active.id == U64_MAX) {
			latency_stop("interval id exhausted");
			goto out;
		}
		active.id++;
		/* Adjacent intervals share this boundary; their interiors never overlap. */
		active.start_ns = active.end_ns;
		memset(active.totals, 0, sizeof(active.totals));
		active.read_lpns = 0;
		active.dram_hits = 0;
		active.flash_data_reads = 0;
		active.flash_data_mapping_hits = 0;
	}

	if (all->count == U64_MAX) {
		latency_stop("interval request count exhausted");
		goto out;
	}
	/* All fields are nonnegative, and each subgroup is a subset of the
	 * aggregate, so checking the aggregate also bounds the subgroup sums.
	 */
	for (i = 0; i < LAT_NR_COMPONENTS; i++) {
		if (check_add_overflow(all->sums[i], sample->ns[i], &sum)) {
			latency_stop("interval latency sum overflow");
			goto out;
		}
	}
	for (i = 0; i < LAT_NR_COUNTERS; i++) {
		if (check_add_overflow(all->counts[i], sample->counts[i], &sum)) {
			latency_stop("interval operation count overflow");
			goto out;
		}
	}
	if (work->status == NVME_SC_SUCCESS && hits->read_lpns) {
		if (check_add_overflow(active.read_lpns, hits->read_lpns, &read_lpns) ||
		    check_add_overflow(active.dram_hits, hits->dram_hits, &dram_hits) ||
		    check_add_overflow(active.flash_data_reads, hits->flash_data_reads,
				       &flash_data_reads) ||
		    check_add_overflow(active.flash_data_mapping_hits, hits->flash_data_mapping_hits,
				       &flash_data_mapping_hits)) {
			latency_stop("interval read hit statistics overflow");
			goto out;
		}
		active.read_lpns = read_lpns;
		active.dram_hits = dram_hits;
		active.flash_data_reads = flash_data_reads;
		active.flash_data_mapping_hits = flash_data_mapping_hits;
		/* Every Group count is bounded by the checked interval totals. */
		if (active.model)
			latency_add_model_hits(hits);
	}
	nvmev_gc_complete(&active.gc, &work->gc);
	latency_add_sample(all, sample);
	/* The dispatcher sets at most one host count, based on the NVMe opcode. */
	if (sample->counts[LAT_HOST_READ_COUNT])
		latency_add_sample(&active.totals[LATENCY_HOST_READ], sample);
	else if (sample->counts[LAT_HOST_WRITE_COUNT])
		latency_add_sample(&active.totals[LATENCY_HOST_WRITE], sample);
	active.end_ns = completion;
out:
	spin_unlock_irqrestore(&latency_lock, flags);
	nvmev_gc_free(&work->gc.details);
}

static void latency_write_record(u64 id, const struct latency_totals *totals,
				 struct latency_log *log)
{
	/* Keep aligned rows even when the interval contains no requests of this type. */
	u64 divisor = max_t(u64, totals->count, 1);
	char line[LATENCY_LINE_SIZE];
	int i, len, ret;

	if (log->failed)
		return;
	len = scnprintf(line, sizeof(line), "Lat, %llu", id);
	for (i = 0; i < LAT_NR_COMPONENTS; i++)
		len += scnprintf(line + len, sizeof(line) - len, ", %llu",
				 div64_u64(totals->sums[i], divisor));
	for (i = 0; i < LAT_NR_COUNTERS; i++)
		len += scnprintf(line + len, sizeof(line) - len, ", %llu", totals->counts[i]);

	if (log->initialized)
		ret = NVMEV_LOG_FILE(log->path, "%s", line);
	else
		ret = NVMEV_LOG_FILE_RESET(log->path, "%s", line);
	if (ret) {
		/* A partial write is possible: do not retry and duplicate a record. */
		log->failed = true;
		NVMEV_ERROR("Latency log interval=%llu path=%s failed: %d\n", id, log->path, ret);
		return;
	}
	log->initialized = true;
}

static void latency_write_cache_hits(const struct latency_interval *record)
{
	int err;

	if (cache_hit_log_failed)
		return;
	err = NVMEV_LOG_FILE(CACHE_HIT_LOG_PATH, "%llu, %llu, %llu",
			     record->id, record->read_lpns, record->dram_hits);
	if (err) {
		cache_hit_log_failed = true;
		NVMEV_ERROR("Cache hit log interval=%llu failed: %d\n", record->id, err);
	}
}

static void latency_write_dftl_flash_hits(const struct latency_interval *record)
{
	int err;

	if (!dftl_flash_hit_log_enabled)
		return;
	err = NVMEV_LOG_FILE(DFTL_FLASH_HIT_LOG_PATH, "%llu, %llu, %llu", record->id,
			     record->flash_data_reads, record->flash_data_mapping_hits);
	if (err) {
		dftl_flash_hit_log_enabled = false;
		NVMEV_ERROR("DFTL flash cache hit log interval=%llu failed: %d\n", record->id, err);
	}
}

static void latency_write_model_hits(const struct latency_interval *record)
{
	size_t used, i = 0;
	u32 n, p;
	int err;

	if (!record->model || model_hit_log_failed)
		return;

	used = scnprintf(model_output, model_output_capacity, "%llu\n", record->id);
	for (n = 0; n < nvmev_vdev->nr_ns; n++) {
		const struct nvmev_ns *ns = &nvmev_vdev->ns[n];
		const struct lea_ftl *ftls = ns->ftls;

		if (!nvmev_ftl_uses_lea_groups(ns->ftl_ops))
			continue;
		for (p = 0; p < ns->nr_parts; p++) {
			u64 gid;

			for (gid = 0; gid < ftls[p].n_tpages; gid++, i++) {
				const struct model_hit_totals *group = &record->model[i];

				used += scnprintf(model_output + used, model_output_capacity - used,
						  "ns%u_part%u_group%llu, %llu, %llu\n",
						  ns->id + 1, p, gid, group->read_lpns, group->hits);
			}
		}
	}
	err = nvmev_log_file_append(MODEL_HIT_LOG_PATH, model_output, used);
	if (err) {
		model_hit_log_failed = true;
		NVMEV_ERROR("LeaFTL model hit log interval=%llu failed: %d\n", record->id, err);
	}
}

void nvmev_latency_flush(void)
{
	struct latency_log *all_log = &latency_logs[LATENCY_ALL];
	/* Dispatcher (or exit after thread stop) is the sole consumer. */
	static struct latency_interval record;
	unsigned long flags;
	const char *reason;
	unsigned int drained;

	/* The dispatcher polls frequently; leave the lock alone when nothing is due. */
	if ((all_log->failed && stop_reported) ||
	    (!READ_ONCE(pending_count) && (!READ_ONCE(stop_reason) || stop_reported)))
		return;

	/* Bound dispatcher work even when a very small interval is configured. */
	for (drained = 0; drained < LATENCY_PENDING_RECORDS; drained++) {
		spin_lock_irqsave(&latency_lock, flags);
		if (!pending_count) {
			spin_unlock_irqrestore(&latency_lock, flags);
			break;
		}
		record = pending[pending_head];
		pending[pending_head].gc.details = (struct gc_detail_list){};
		pending[pending_head].model = model_spare;
		model_spare = record.model;
		pending_head = (pending_head + 1) % LATENCY_PENDING_RECORDS;
		pending_count--;
		spin_unlock_irqrestore(&latency_lock, flags);

		nvmev_gc_write(record.id, false, &record.gc);
		latency_write_record(record.id, &record.totals[LATENCY_ALL], all_log);
		if (all_log->failed) {
			spin_lock_irqsave(&latency_lock, flags);
			latency_stop("interval file write failed");
			spin_unlock_irqrestore(&latency_lock, flags);
			break;
		}
		latency_write_cache_hits(&record);
		latency_write_dftl_flash_hits(&record);
		latency_write_model_hits(&record);
		if (model_spare)
			memset(model_spare, 0, nr_model_groups * sizeof(*model_spare));
		nvmev_leaftl_log_interval(record.id, record.end_ns);
		latency_write_record(record.id, &record.totals[LATENCY_HOST_READ],
				     &latency_logs[LATENCY_HOST_READ]);
		latency_write_record(record.id, &record.totals[LATENCY_HOST_WRITE],
				     &latency_logs[LATENCY_HOST_WRITE]);
	}

	spin_lock_irqsave(&latency_lock, flags);
	reason = stop_reason;
	spin_unlock_irqrestore(&latency_lock, flags);
	if (reason && !stop_reported) {
		stop_reported = true;
		NVMEV_ERROR("Latency statistics stopped: %s; device I/O continues\n", reason);
	}
	/* Never publish the active (unfinished) interval, including at module exit. */
}

void nvmev_latency_finish(void)
{
	nvmev_latency_flush();
	if (active.totals[LATENCY_ALL].count)
		nvmev_gc_write(active.id, true, &active.gc);
	nvmev_leaftl_log_finish();
}
