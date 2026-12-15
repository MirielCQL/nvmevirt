// SPDX-License-Identifier: GPL-2.0-only
#ifndef NVMEV_GC_USER_TEST
#include <linux/moduleparam.h>
#include <linux/slab.h>
#include "nvmev.h"
#include "ssd.h"
#include "nvmev_log.h"
#endif

#define GC_DIR "/home/miriel/myFiles/nvmevirt/result/"
#define INTERVAL_PATH GC_DIR "gc_interval.csv"
#define EVENT_PATH GC_DIR "gc_events.csv"
#define GC_COLUMNS "host_requests,failed_host_requests,host_write_bytes,gc_triggered_requests," \
	"gc_events,gc_failures,reclaimed_lines,moved_data_bytes,moved_mapping_bytes," \
	"net_reclaimed_bytes,gc_nand_reads,gc_nand_programs,gc_nand_erases,gc_blocking_ns," \
	"unknown_blocking_events,group_hits,mapping_reads,oob_reads,entry_hits,model_attempts," \
	"model_hits,fallback_reads,training_samples,dropped_details"

static bool gc_log = true, gc_log_events;
module_param(gc_log, bool, 0444);
module_param(gc_log_events, bool, 0444);
MODULE_PARM_DESC(gc_log, "Collect per-completion-interval GC statistics");
MODULE_PARM_DESC(gc_log_events, "Also buffer detailed GC events until their host completion interval closes");

static const char *const ops[] = { "read", "write", "flush" };
static const char *const kinds[] = { "data", "translation", "shared" };
struct gc_detail {
	struct gc_detail *next;
	struct nvmev_gc_event event;
};

/* Only the dispatcher mutates these. Each enqueue transfers one request to its worker. */
static struct nvmev_gc_request dispatch;
static struct nvmev_gc_event *active_event;
static u32 ns_index;
static u64 next_event, request_id, request_start;
static bool interval_failed, detail_failed;

void nvmev_gc_init(void)
{
	/* Standalone module reloads may reuse result/ without a runner archive. */
	if (!gc_log && nvmev_log_file_clear(INTERVAL_PATH))
		NVMEV_ERROR("Unable to clear old GC interval log\n");
	if ((!gc_log || !gc_log_events) && nvmev_log_file_clear(EVENT_PATH))
		NVMEV_ERROR("Unable to clear old GC event log\n");
	if (gc_log && nvmev_log_file_reset(INTERVAL_PATH, "interval_id,partial,nsid,partition,op," GC_COLUMNS)) {
		interval_failed = true;
		NVMEV_ERROR("GC interval log initialization failed\n");
	}
	if (gc_log && gc_log_events && nvmev_log_file_reset(EVENT_PATH,
	    "interval_id,event_id,parent_id,request_id,request_start_ns,nsid,partition,op,kind,victim_lines,victim_ids,valid_bytes,reclaimed_lines,moved_data_bytes,moved_mapping_bytes,net_reclaimed_bytes,nand_reads,nand_programs,nand_erases,start_ns,end_ns,status")) {
		detail_failed = true;
		NVMEV_ERROR("GC event log initialization failed\n");
	}
}

void nvmev_gc_dispatch(u8 opcode, u64 start)
{
	if (!gc_log)
		return;
	memset(&dispatch, 0, sizeof(dispatch));
	switch (opcode) {
	case nvme_cmd_read: dispatch.op = GC_HOST_READ; break;
	case nvme_cmd_write: dispatch.op = GC_HOST_WRITE; break;
	case nvme_cmd_flush: dispatch.op = GC_HOST_FLUSH; break;
	default: dispatch.op = GC_OPS; break;
	}
	request_id++;
	request_start = start;
}

void nvmev_gc_namespace(u32 index)
{
	ns_index = index;
}

void nvmev_gc_add(u32 part, enum nvmev_gc_metric metric, u64 count)
{
	if (gc_log && dispatch.op < GC_OPS)
		dispatch.parts[ns_index][part].value[metric] += count;
}

void nvmev_gc_host(const struct nvmev_ns *ns, const struct nvme_command *cmd, bool success)
{
	u64 slba, nlb, sectors;
	u64 start, end, first, last, lpn;
	u32 part;

	if (!gc_log || dispatch.op >= GC_OPS)
		return;
	if (dispatch.op == GC_HOST_FLUSH) {
		for (part = 0; part < ns->nr_parts; part++) {
			nvmev_gc_add(part, GC_HOST_REQUESTS, 1);
			nvmev_gc_add(part, GC_FAILED_REQUESTS, !success);
		}
		return;
	}
	slba = le64_to_cpu(cmd->rw.slba);
	nlb = 1ULL + le16_to_cpu(cmd->rw.length);
	sectors = BYTE_TO_LBA(ns->size);
	if (slba >= sectors || nlb > sectors - slba)
		return; /* Invalid range has no partition attribution. */
	start = LBA_TO_BYTE(slba);
	end = start + LBA_TO_BYTE(nlb);
	first = start / 4096;
	last = (end - 1) / 4096;
	for (part = 0; part < ns->nr_parts; part++) {
		u64 pages, bytes;

		lpn = first + (part + ns->nr_parts - first % ns->nr_parts) % ns->nr_parts;
		if (lpn > last)
			continue;
		nvmev_gc_add(part, GC_HOST_REQUESTS, 1);
		nvmev_gc_add(part, GC_FAILED_REQUESTS, !success);
		if (!success || dispatch.op != GC_HOST_WRITE)
			continue;
		pages = 1 + div_u64(last - lpn, ns->nr_parts);
		bytes = pages * 4096;
		if (lpn == first)
			bytes -= start % 4096;
		if (lpn + (pages - 1) * ns->nr_parts == last)
			bytes -= last * 4096 + 4096 - end;
		nvmev_gc_add(part, GC_HOST_WRITE_BYTES, bytes);
	}
}

void nvmev_gc_enqueue(struct nvmev_gc_request *request)
{
	if (gc_log) {
		*request = dispatch;
		dispatch.details = (struct gc_detail_list){};
	}
}

void nvmev_gc_begin(struct nvmev_gc_event *e, u32 part, enum nvmev_gc_kind kind, u64 start)
{
	*e = (struct nvmev_gc_event){ .part = part, .kind = kind, .start = start, .end = start };
	if (!gc_log)
		return;
	e->nsid = ns_index + 1;
	e->op = dispatch.op;
	e->id = ++next_event;
	e->request_id = request_id;
	e->request_start = request_start;
	e->parent = active_event;
	e->parent_id = active_event ? active_event->id : 0;
	active_event = e;
}

void nvmev_gc_nand(int cmd, u64 done)
{
	struct nvmev_gc_event *e = active_event;

	if (!e)
		return;
	e->reads += cmd == NAND_READ;
	e->programs += cmd == NAND_WRITE;
	e->erases += cmd == NAND_ERASE;
	e->end = max(e->end, done);
}

static void append_details(struct gc_detail_list *to, struct gc_detail_list from)
{
	if (!from.first)
		return;
	if (to->last)
		to->last->next = from.first;
	else
		to->first = from.first;
	to->last = from.last;
}

void nvmev_gc_end(struct nvmev_gc_event *e, int status, u64 end, s64 blocking_ns)
{
	s64 *v;
	struct gc_detail *detail;

	if (!gc_log)
		return;
	active_event = e->parent;
	e->status = status;
	e->end = max(e->end, end);
	v = dispatch.parts[ns_index][e->part].value;
	v[GC_TRIGGERED] = 1;
	v[status ? GC_FAILURES : GC_EVENTS]++;
	v[GC_LINES] += e->lines;
	v[GC_DATA_BYTES] += e->data_bytes;
	v[GC_MAPPING_BYTES] += e->mapping_bytes;
	v[GC_NET_BYTES] += e->net_bytes;
	v[GC_READS] += e->reads;
	v[GC_PROGRAMS] += e->programs;
	v[GC_ERASES] += e->erases;
	/* The outermost blocking cursor already includes nested translation GC. */
	if (!active_event) {
		if (blocking_ns < 0)
			v[GC_UNKNOWN_BLOCKING]++;
		else
			v[GC_BLOCKING_NS] += blocking_ns;
	}
	if (!gc_log_events)
		return;
	if (READ_ONCE(detail_failed)) {
		v[GC_DROPPED_DETAILS]++;
		return;
	}
	detail = kmalloc(sizeof(*detail), GFP_KERNEL);
	if (!detail) {
		v[GC_DROPPED_DETAILS]++;
		return;
	}
	detail->event = *e;
	detail->event.parent = NULL;
	detail->next = NULL;
	append_details(&dispatch.details, (struct gc_detail_list){ detail, detail });
}

void nvmev_gc_complete(struct nvmev_gc_interval *interval, struct nvmev_gc_request *request)
{
	u32 ns, p, k;

	if (!gc_log || request->op >= GC_OPS)
		return;
	for (ns = 0; ns < NR_NAMESPACES; ns++)
		for (p = 0; p < SSD_PARTITIONS; p++) {
			s64 *v = interval->parts[ns][p][request->op].value;
			/* A write-buffer drain can collect on a different partition. */
			if (request->parts[ns][p].value[GC_TRIGGERED])
				request->parts[ns][p].value[GC_HOST_REQUESTS] = 1;
			for (k = 0; k < GC_METRICS; k++)
				v[k] += request->parts[ns][p].value[k];
		}
	append_details(&interval->details, request->details);
	request->details = (struct gc_detail_list){};
}

void nvmev_gc_free(struct gc_detail_list *list)
{
	while (list->first) {
		struct gc_detail *entry = list->first;
		list->first = entry->next;
		kfree(entry);
	}
	list->last = NULL;
}

/* Single consumer, outside latency_lock; at most one buffered block in flight. */
static char text_buffer[16384];
static void write_details(u64 id, struct gc_detail_list *list)
{
	struct gc_detail *d;
	size_t used = 0;

	for (d = list->first; d && !detail_failed; d = d->next) {
		const struct nvmev_gc_event *e = &d->event;
		char victims[NVMEV_GC_MAX_VICTIMS * 12];
		size_t len = 0;
		u32 i;

		for (i = 0; i < e->victims; i++)
			len += scnprintf(victims + len, sizeof(victims) - len,
					 "%s%u", i ? "|" : "", e->victim_ids[i]);
		victims[len] = 0;
		used += scnprintf(text_buffer + used, sizeof(text_buffer) - used,
			"%llu,%llu,%llu,%llu,%llu,%u,%u,%s,%s,%u,%s,%llu,%u,%llu,%llu,%lld,%llu,%llu,%llu,%llu,%llu,%d\n",
			id, e->id, e->parent_id, e->request_id, e->request_start, e->nsid,
			e->part, ops[e->op], kinds[e->kind], e->victims, victims, e->valid_bytes, e->lines,
			e->data_bytes, e->mapping_bytes, e->net_bytes, e->reads, e->programs,
			e->erases, e->start, e->end, e->status);
		if (!d->next || sizeof(text_buffer) - used < 512) {
			if (nvmev_log_file_append(EVENT_PATH, text_buffer, used)) {
				WRITE_ONCE(detail_failed, true);
				NVMEV_ERROR("GC event log write failed at interval %llu\n", id);
			}
			used = 0;
		}
	}
	nvmev_gc_free(list);
}

void nvmev_gc_write(u64 id, bool partial, struct nvmev_gc_interval *interval)
{
	u32 ns, p, op, k;
	size_t used;

	if (!gc_log)
		return;
	write_details(id, &interval->details);
	for (ns = 0; ns < NR_NAMESPACES && !interval_failed; ns++)
		for (p = 0; p < SSD_PARTITIONS && !interval_failed; p++) {
			used = 0;
			for (op = 0; op < GC_OPS; op++) {
				s64 *v = interval->parts[ns][p][op].value;
				used += scnprintf(text_buffer + used, sizeof(text_buffer) - used,
						  "%llu,%u,%u,%u,%s", id, partial, ns + 1, p, ops[op]);
				for (k = 0; k < GC_METRICS; k++) {
					if (k == GC_BLOCKING_NS && v[GC_UNKNOWN_BLOCKING])
						text_buffer[used++] = ',';
					else
						used += scnprintf(text_buffer + used, sizeof(text_buffer) - used,
								  ",%lld", v[k]);
				}
				text_buffer[used++] = '\n';
			}
			if (nvmev_log_file_append(INTERVAL_PATH, text_buffer, used)) {
				interval_failed = true;
				NVMEV_ERROR("GC interval log write failed at interval %llu\n", id);
			}
		}
}
