/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef _NVMEV_LATENCY_H
#define _NVMEV_LATENCY_H

#include <linux/overflow.h>
#include <linux/types.h>

/* Output order is part of the itvlatency.txt format. All values are in ns. */
enum nvmev_latency_component {
	LAT_TOTAL,
	LAT_DISPATCH,
	LAT_WORKER_QUEUE,
	LAT_COPY,
	LAT_COMPLETION_WAIT,
	LAT_FIRMWARE,
	LAT_LUN_QUEUE,
	LAT_NAND_CHANNEL,
	LAT_PCIE,
	LAT_READ,
	LAT_PROGRAM,
	LAT_ERASE,
	LAT_GC_READ,
	LAT_GC_PROGRAM,
	LAT_GC_ERASE,
	LAT_FLUSH_WAIT,
	LAT_NR_COMPONENTS,
};

/* Appended after latency averages; these are interval totals, not averages. */
enum nvmev_latency_counter {
	LAT_HOST_READ_COUNT,
	LAT_HOST_WRITE_COUNT,
	LAT_FLASH_READ_COUNT,
	LAT_FLASH_WRITE_COUNT,
	LAT_NR_COUNTERS,
};

/* Owned by the dispatcher until enqueue, then by the assigned I/O worker. */
struct nvmev_latency_sample {
	u64 ns[LAT_NR_COMPONENTS];
	u64 counts[LAT_NR_COUNTERS];
	bool invalid;
};

static inline void nvmev_latency_count(struct nvmev_latency_sample *sample,
				      enum nvmev_latency_counter counter)
{
	u64 count;

	if (!sample || sample->invalid)
		return;
	if (check_add_overflow(sample->counts[counter], 1ULL, &count)) {
		sample->invalid = true;
		return;
	}
	sample->counts[counter] = count;
}

static inline void nvmev_latency_add(struct nvmev_latency_sample *sample,
				    enum nvmev_latency_component component, u64 ns)
{
	u64 sum;

	if (!sample || sample->invalid)
		return;
	if (check_add_overflow(sample->ns[component], ns, &sum)) {
		sample->invalid = true;
		return;
	}
	sample->ns[component] = sum;
}

static inline void nvmev_latency_span(struct nvmev_latency_sample *sample,
				     enum nvmev_latency_component component,
				     u64 start, u64 end)
{
	if (!sample)
		return;
	if (end < start) {
		sample->invalid = true;
		return;
	}
	nvmev_latency_add(sample, component, end - start);
}

struct nvmev_io_work;

void nvmev_latency_init(void);
void nvmev_latency_cleanup(void);
void nvmev_latency_begin(u64 start_ns);
void nvmev_latency_complete(struct nvmev_io_work *work);
/* Only the dispatcher, or module exit after stopping all threads, may drain. */
void nvmev_latency_flush(void);
/* Drain closed intervals and wait for their asynchronous Group output. */
void nvmev_latency_finish(void);

#endif /* _NVMEV_LATENCY_H */
