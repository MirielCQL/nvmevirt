// SPDX-License-Identifier: GPL-2.0-only
#ifndef NVMEV_GC_LOG_H
#define NVMEV_GC_LOG_H

/* Keep interval totals in command, byte and nanosecond units across all FTLs. */
enum nvmev_gc_metric {
	GC_HOST_REQUESTS, GC_FAILED_REQUESTS, GC_HOST_WRITE_BYTES, GC_TRIGGERED, GC_EVENTS, GC_FAILURES,
	GC_LINES, GC_DATA_BYTES, GC_MAPPING_BYTES, GC_NET_BYTES,
	GC_READS, GC_PROGRAMS, GC_ERASES, GC_BLOCKING_NS, GC_UNKNOWN_BLOCKING,
	GC_GROUP_HITS, GC_MAPPING_READS, GC_OOB_READS, GC_ENTRY_HITS, GC_MODEL_ATTEMPTS,
	GC_MODEL_HITS, GC_FALLBACK_READS, GC_TRAINING_SAMPLES, GC_DROPPED_DETAILS,
	GC_METRICS
};

enum nvmev_gc_op { GC_HOST_READ, GC_HOST_WRITE, GC_HOST_FLUSH, GC_OPS };
enum nvmev_gc_kind { GC_DATA, GC_TRANSLATION, GC_SHARED };

struct nvmev_gc_totals {
	s64 value[GC_METRICS];
};

#define NVMEV_GC_MAX_VICTIMS 5 /* largest batch supported by the FTLs */
struct nvmev_gc_event {
	struct nvmev_gc_event *parent;
	u64 id, parent_id, request_id, request_start, start, end;
	u64 valid_bytes, data_bytes, mapping_bytes, reads, programs, erases;
	s64 net_bytes;
	u32 nsid, part, victims, lines;
	u32 victim_ids[NVMEV_GC_MAX_VICTIMS];
	enum nvmev_gc_kind kind;
	enum nvmev_gc_op op;
	int status;
};

struct gc_detail;
struct gc_detail_list {
	struct gc_detail *first, *last;
};

struct nvmev_gc_request {
	struct nvmev_gc_totals parts[NR_NAMESPACES][SSD_PARTITIONS];
	struct gc_detail_list details;
	enum nvmev_gc_op op;
};
struct nvmev_gc_interval {
	struct nvmev_gc_totals parts[NR_NAMESPACES][SSD_PARTITIONS][GC_OPS];
	struct gc_detail_list details;
};

struct nvme_command;
struct nvmev_ns;
void nvmev_gc_init(void);
void nvmev_gc_dispatch(u8 opcode, u64 start);
void nvmev_gc_namespace(u32 index);
void nvmev_gc_host(const struct nvmev_ns *ns, const struct nvme_command *cmd, bool success);
void nvmev_gc_enqueue(struct nvmev_gc_request *request);
void nvmev_gc_complete(struct nvmev_gc_interval *interval, struct nvmev_gc_request *request);
void nvmev_gc_write(u64 id, bool partial, struct nvmev_gc_interval *interval);
void nvmev_gc_free(struct gc_detail_list *list);
void nvmev_gc_begin(struct nvmev_gc_event *e, u32 part, enum nvmev_gc_kind kind, u64 start);
void nvmev_gc_end(struct nvmev_gc_event *e, int status, u64 end, s64 blocking_ns);
void nvmev_gc_nand(int cmd, u64 done);
void nvmev_gc_add(u32 part, enum nvmev_gc_metric metric, u64 count);

#endif
