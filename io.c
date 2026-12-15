// SPDX-License-Identifier: GPL-2.0-only

#include <linux/delay.h>
#include <linux/kthread.h>
#include <linux/ktime.h>
#include <linux/highmem.h>
#include <linux/sched/clock.h>
#include <linux/slab.h>

#include "nvmev.h"
#include "dma.h"

#include "ssd.h"
#include "ftl.h"

#undef PERF_DEBUG

#define sq_entry(entry_id) sq->sq[SQ_ENTRY_TO_PAGE_NUM(entry_id)][SQ_ENTRY_TO_PAGE_OFFSET(entry_id)]
#define cq_entry(entry_id) cq->cq[CQ_ENTRY_TO_PAGE_NUM(entry_id)][CQ_ENTRY_TO_PAGE_OFFSET(entry_id)]

extern bool io_using_dma;

static inline unsigned int __get_io_worker(int sqid)
{
#ifdef CONFIG_NVMEV_IO_WORKER_BY_SQ
	return (sqid - 1) % nvmev_vdev->config.nr_io_workers;
#else
	return nvmev_vdev->io_worker_turn;
#endif
}

static inline unsigned long long __get_wallclock(void)
{
	return cpu_clock(nvmev_vdev->config.cpu_nr_dispatcher);
}

static inline size_t __cmd_io_offset(struct nvme_rw_command *cmd)
{
	return le64_to_cpu(cmd->slba) << LBA_BITS;
}

static inline size_t __cmd_io_size(struct nvme_rw_command *cmd)
{
	return ((size_t)le16_to_cpu(cmd->length) + 1) << LBA_BITS;
}

/* MDTS limits a request to 64 pages; PRP1 may add one unaligned page. */
#define NVMEV_MAX_PRPS ((1U << MDTS) + 1)

static void *__map_prp_page(u64 paddr, bool *remapped)
{
	*remapped = !pfn_valid(PRP_PFN(paddr));
	if (*remapped)
		return memremap(paddr & PAGE_MASK, PAGE_SIZE, MEMREMAP_WT);
	return kmap_local_page(pfn_to_page(PRP_PFN(paddr)));
}

static void __unmap_prp_page(void *base, bool remapped)
{
	if (remapped)
		memunmap(base);
	else
		kunmap_local(base);
}

/* Resolve PRP1, a direct PRP2, or a (possibly chained) PRP list. */
static int __collect_rw_prps(struct nvme_rw_command *cmd, u64 *prps)
{
	size_t remaining = __cmd_io_size(cmd);
	u64 paddr = le64_to_cpu(cmd->prp1);
	u64 list_addr = le64_to_cpu(cmd->prp2);
	void *list_base = NULL;
	bool remapped = false;
	size_t list_offset;
	int count = 0;

	if (!paddr || (paddr & 3))
		return -EINVAL;
	prps[count++] = paddr;
	remaining -= min_t(size_t, remaining, PAGE_SIZE - (paddr & PAGE_OFFSET_MASK));
	if (!remaining)
		return count;

	if (remaining <= PAGE_SIZE) {
		if (!list_addr || (list_addr & PAGE_OFFSET_MASK))
			return -EINVAL;
		prps[count++] = list_addr;
		return count;
	}

	if (!list_addr || (list_addr & (sizeof(__le64) - 1)))
		return -EINVAL;
	list_offset = list_addr & PAGE_OFFSET_MASK;
	list_base = __map_prp_page(list_addr, &remapped);
	if (!list_base)
		return -ENOMEM;

	while (remaining) {
		paddr = le64_to_cpu(*(__le64 *)(list_base + list_offset));
		if (!paddr || (paddr & PAGE_OFFSET_MASK))
			goto invalid;

		/* The final list entry links to another page if data remains. */
		if (list_offset == PAGE_SIZE - sizeof(__le64) && remaining > PAGE_SIZE) {
			__unmap_prp_page(list_base, remapped);
			list_base = __map_prp_page(paddr, &remapped);
			if (!list_base)
				return -ENOMEM;
			list_offset = 0;
			continue;
		}

		if (count >= NVMEV_MAX_PRPS)
			goto invalid;
		prps[count++] = paddr;
		remaining -= min_t(size_t, remaining, PAGE_SIZE);
		list_offset += sizeof(__le64);
	}

	__unmap_prp_page(list_base, remapped);
	return count;

invalid:
	__unmap_prp_page(list_base, remapped);
	return -EINVAL;
}

static u32 __do_perform_io(int sqid, int sq_entry)
{
	struct nvmev_submission_queue *sq = nvmev_vdev->sqes[sqid];
	struct nvme_rw_command *cmd = &sq_entry(sq_entry).rw;
	struct nvmev_ns *ns = &nvmev_vdev->ns[le32_to_cpu(cmd->nsid) - 1];
	u64 prps[NVMEV_MAX_PRPS];
	size_t offset = __cmd_io_offset(cmd);
	size_t remaining = __cmd_io_size(cmd);
	int count = __collect_rw_prps(cmd, prps);
	int i = 0;

	if (count < 0)
		return count == -EINVAL ? NVME_SC_INVALID_FIELD : NVME_SC_DATA_XFER_ERROR;

	while (remaining && i < count) {
		u64 paddr = prps[i++];
		size_t mem_offset = paddr & PAGE_OFFSET_MASK;
		size_t io_size = min_t(size_t, remaining, PAGE_SIZE - mem_offset);

		if (io_using_dma) {
			dma_addr_t storage_addr = nvmev_vdev->config.storage_start +
				(ns->mapped - nvmev_vdev->storage_mapped) + offset;
			int error;

			/* Keep the existing DMA coalescing of physically contiguous pages. */
			while (i < count && io_size < remaining && prps[i] == paddr + io_size) {
				io_size += min_t(size_t, remaining - io_size, PAGE_SIZE);
				i++;
			}
			if (cmd->opcode == nvme_cmd_write)
				error = ioat_dma_submit(paddr, storage_addr, io_size);
			else
				error = ioat_dma_submit(storage_addr, paddr, io_size);
			if (error)
				return NVME_SC_DATA_XFER_ERROR;
		} else {
			bool remapped;
			void *base = __map_prp_page(paddr, &remapped);

			if (!base)
				return NVME_SC_DATA_XFER_ERROR;
			if (cmd->opcode == nvme_cmd_write)
				memcpy(ns->mapped + offset, base + mem_offset, io_size);
			else
				memcpy(base + mem_offset, ns->mapped + offset, io_size);
			__unmap_prp_page(base, remapped);
		}
		remaining -= io_size;
		offset += io_size;
	}

	return remaining ? NVME_SC_DATA_XFER_ERROR : NVME_SC_SUCCESS;
}

static void __insert_req_sorted(unsigned int entry, struct nvmev_io_worker *worker,
				unsigned long nsecs_target)
{
	/**
	 * Requests are placed in @work_queue sorted by their target time.
	 * @work_queue is statically allocated and the ordered list is
	 * implemented by chaining the indexes of entries with @prev and @next.
	 * This implementation is nasty but we do this way over dynamically
	 * allocated linked list to minimize the influence of dynamic memory allocation.
	 * Also, this O(n) implementation can be improved to O(logn) scheme with
	 * e.g., red-black tree but....
	 */
	if (worker->io_seq == -1) {
		worker->io_seq = entry;
		worker->io_seq_end = entry;
	} else {
		unsigned int curr = worker->io_seq_end;

		while (curr != -1) {
			if (worker->work_queue[curr].nsecs_target <= worker->latest_nsecs)
				break;

			if (worker->work_queue[curr].nsecs_target <= nsecs_target)
				break;

			curr = worker->work_queue[curr].prev;
		}

		if (curr == -1) { /* Head inserted */
			worker->work_queue[worker->io_seq].prev = entry;
			worker->work_queue[entry].next = worker->io_seq;
			worker->io_seq = entry;
		} else if (worker->work_queue[curr].next == -1) { /* Tail */
			worker->work_queue[entry].prev = curr;
			worker->io_seq_end = entry;
			worker->work_queue[curr].next = entry;
		} else { /* In between */
			worker->work_queue[entry].prev = curr;
			worker->work_queue[entry].next = worker->work_queue[curr].next;

			worker->work_queue[worker->work_queue[entry].next].prev = entry;
			worker->work_queue[curr].next = entry;
		}
	}
}

static struct nvmev_io_worker *__allocate_work_queue_entry(int sqid, unsigned int *entry)
{
	unsigned int io_worker_turn = __get_io_worker(sqid);
	struct nvmev_io_worker *worker = &nvmev_vdev->io_workers[io_worker_turn];
	unsigned int e = worker->free_seq;
	struct nvmev_io_work *w = worker->work_queue + e;

	if (worker->free_count <= 1 || w->next >= NR_MAX_PARALLEL_IO) {
		WARN_ON_ONCE("IO queue is almost full");
		return NULL;
	}

	if (++io_worker_turn == nvmev_vdev->config.nr_io_workers)
		io_worker_turn = 0;
	nvmev_vdev->io_worker_turn = io_worker_turn;

	worker->free_seq = w->next;
	worker->free_count--;
	BUG_ON(worker->free_seq >= NR_MAX_PARALLEL_IO);
	*entry = e;

	return worker;
}

static void __enqueue_io_req(int sqid, int cqid, int sq_entry, unsigned long long nsecs_start,
			     struct nvmev_result *ret)
{
	struct nvmev_submission_queue *sq = nvmev_vdev->sqes[sqid];
	struct nvmev_io_worker *worker;
	struct nvmev_io_work *w;
	unsigned int entry;

	worker = __allocate_work_queue_entry(sqid, &entry);
	/* The dispatcher reserves enough entries before advancing the FTL. */
	NVMEV_ASSERT(worker);

	w = worker->work_queue + entry;

	NVMEV_DEBUG_VERBOSE("%s/%u[%d], sq %d cq %d, entry %d, %llu + %llu\n", worker->thread_name, entry,
		    sq_entry(sq_entry).rw.opcode, sqid, cqid, sq_entry, nsecs_start,
		    ret->nsecs_target - nsecs_start);

	/////////////////////////////////
	w->sqid = sqid;
	w->cqid = cqid;
	w->sq_entry = sq_entry;
	w->command_id = sq_entry(sq_entry).common.command_id;
	w->nsecs_start = nsecs_start;
	nvmev_latency_begin(nsecs_start);
	w->nsecs_enqueue = __get_wallclock();
	w->nsecs_copy_start = 0;
	w->nsecs_copy_done = 0;
	w->nsecs_cq_filled = 0;
	nvmev_gc_enqueue(&w->gc);
	w->latency = ret->latency;
	w->read_hits = ret->read_hits;
	/* Count accepted host commands once; failed dispatch attempts never enqueue. */
	if (sq_entry(sq_entry).common.opcode == nvme_cmd_read)
		nvmev_latency_count(&w->latency, LAT_HOST_READ_COUNT);
	else if (sq_entry(sq_entry).common.opcode == nvme_cmd_write)
		nvmev_latency_count(&w->latency, LAT_HOST_WRITE_COUNT);
	w->latency_worker_started = false;
	w->nsecs_target = ret->nsecs_target;
	w->status = ret->status;
	w->result0 = (unsigned int)(ret->result & 0xFFFFFFFF);
	w->result1 = (unsigned int)(ret->result >> 32);
	w->is_completed = false;
	w->is_copied = ret->status != NVME_SC_SUCCESS ||
		(sq_entry(sq_entry).common.opcode != nvme_cmd_read &&
		 sq_entry(sq_entry).common.opcode != nvme_cmd_write);
	w->prev = -1;
	w->next = -1;

	w->is_internal = false;
	mb(); /* IO worker shall see the updated w at once */

	__insert_req_sorted(entry, worker, ret->nsecs_target);
}

void schedule_internal_operation(int sqid, unsigned long long nsecs_target,
				 struct buffer *write_buffer, size_t buffs_to_release)
{
	struct nvmev_io_worker *worker;
	struct nvmev_io_work *w;
	unsigned int entry;

	worker = __allocate_work_queue_entry(sqid, &entry);
	/* The dispatcher reserves enough entries before advancing the FTL. */
	NVMEV_ASSERT(worker);

	w = worker->work_queue + entry;

	NVMEV_DEBUG_VERBOSE("%s/%u, internal sq %d, %llu + %llu\n", worker->thread_name, entry, sqid,
		    local_clock(), nsecs_target - local_clock());

	/////////////////////////////////
	w->sqid = sqid;
	w->nsecs_start = w->nsecs_enqueue = local_clock();
	w->nsecs_copy_start = 0;
	w->nsecs_copy_done = 0;
	w->nsecs_cq_filled = 0;
	memset(&w->latency, 0, sizeof(w->latency));
	w->latency_worker_started = false;
	w->nsecs_target = nsecs_target;
	w->is_completed = false;
	w->is_copied = true;
	w->prev = -1;
	w->next = -1;

	w->is_internal = true;
	w->write_buffer = write_buffer;
	w->buffs_to_release = buffs_to_release;
	mb(); /* IO worker shall see the updated w at once */

	__insert_req_sorted(entry, worker, nsecs_target);
}

static void __reclaim_completed_reqs(void)
{
	unsigned int turn;

	for (turn = 0; turn < nvmev_vdev->config.nr_io_workers; turn++) {
		struct nvmev_io_worker *worker;
		struct nvmev_io_work *w;

		unsigned int first_entry = -1;
		unsigned int last_entry = -1;
		unsigned int curr;
		int nr_reclaimed = 0;

		worker = &nvmev_vdev->io_workers[turn];

		first_entry = worker->io_seq;
		curr = first_entry;

		while (curr != -1) {
			w = &worker->work_queue[curr];
			if (w->is_completed == true && w->is_copied == true &&
			    w->nsecs_target <= worker->latest_nsecs) {
				last_entry = curr;
				curr = w->next;
				nr_reclaimed++;
			} else {
				break;
			}
		}

		if (last_entry != -1) {
			w = &worker->work_queue[last_entry];
			worker->io_seq = w->next;
			if (w->next != -1) {
				worker->work_queue[w->next].prev = -1;
			}
			w->next = -1;

			w = &worker->work_queue[first_entry];
			w->prev = worker->free_seq_end;

			w = &worker->work_queue[worker->free_seq_end];
			w->next = first_entry;

			worker->free_seq_end = last_entry;
			worker->free_count += nr_reclaimed;
			NVMEV_DEBUG_VERBOSE("%s: %u -- %u, %d\n", __func__,
					first_entry, last_entry, nr_reclaimed);
		}
	}
}

static bool __nvmev_proc_io(int sqid, int sq_entry, size_t *io_size)
{
	struct nvmev_submission_queue *sq = nvmev_vdev->sqes[sqid];
	unsigned long long nsecs_start = __get_wallclock();
	struct nvme_command *cmd = &sq_entry(sq_entry);
	uint32_t nsid = le32_to_cpu(cmd->common.nsid) - 1;
	unsigned int turn, slots = 2;

	struct nvmev_request req = {
		.cmd = cmd,
		.sq_id = sqid,
		.nsecs_start = nsecs_start,
	};
	struct nvmev_result ret = {
		.nsecs_target = nsecs_start,
		.status = NVME_SC_SUCCESS,
	};

#ifdef PERF_DEBUG
	unsigned long long prev_clock = local_clock();
	unsigned long long prev_clock2 = 0;
	unsigned long long prev_clock3 = 0;
	unsigned long long prev_clock4 = 0;
	static unsigned long long clock1 = 0;
	static unsigned long long clock2 = 0;
	static unsigned long long clock3 = 0;
	static unsigned long long counter = 0;
#endif

	if (cmd->common.opcode == nvme_cmd_flush &&
	    le32_to_cpu(cmd->common.nsid) == 0xffffffffU)
		slots = nvmev_ftl_work_slots(nvmev_vdev->ns, nvmev_vdev->nr_ns);
	else if (nsid < nvmev_vdev->nr_ns)
		slots = nvmev_ftl_work_slots(&nvmev_vdev->ns[nsid], 1);

	/* Reclaim before checking capacity so a full queue can make progress. */
	__reclaim_completed_reqs();
	for (turn = 0; turn < nvmev_vdev->config.nr_io_workers; turn++) {
#ifdef CONFIG_NVMEV_IO_WORKER_BY_SQ
		if (turn != __get_io_worker(sqid))
			continue;
#endif
		if (nvmev_vdev->io_workers[turn].free_count < slots)
			return false;
	}

	nvmev_gc_dispatch(cmd->common.opcode, nsecs_start);
	*io_size = 0;
	if (cmd->common.opcode == nvme_cmd_flush &&
	    le32_to_cpu(cmd->common.nsid) == 0xffffffffU) {
		/* Flush with the broadcast NSID applies to every namespace. */
		for (turn = 0; turn < nvmev_vdev->nr_ns; turn++) {
			struct nvmev_ns *ns = &nvmev_vdev->ns[turn];
			struct nvmev_result ns_ret = {
				.nsecs_target = nsecs_start,
				.status = NVME_SC_SUCCESS,
			};

			/* Flush has no post-admission retry: earlier namespaces may be drained. */
			if (!nvmev_ftl_process_io(ns, &req, &ns_ret))
				ns_ret.status = NVME_SC_INTERNAL;
			if (ns_ret.status != NVME_SC_SUCCESS && ret.status == NVME_SC_SUCCESS)
				ret.status = ns_ret.status;
			ret.nsecs_target = max(ret.nsecs_target, ns_ret.nsecs_target);
			/* Broadcast Flush waits for the slowest namespace, once per host I/O. */
			ret.latency.invalid |= ns_ret.latency.invalid;
			{
				u32 k;

				for (k = 0; k < LAT_NR_COMPONENTS; k++) {
					if (k == LAT_FLUSH_WAIT)
						ret.latency.ns[k] = max(ret.latency.ns[k], ns_ret.latency.ns[k]);
					else
						nvmev_latency_add(&ret.latency, k, ns_ret.latency.ns[k]);
				}
				for (k = 0; k < LAT_NR_COUNTERS; k++)
					if (check_add_overflow(ret.latency.counts[k], ns_ret.latency.counts[k],
							       &ret.latency.counts[k]))
						ret.latency.invalid = true;
			}
		}
	} else if (nsid >= nvmev_vdev->nr_ns) {
		ret.status = NVME_SC_INVALID_NS;
	} else {
		struct nvmev_ns *ns = &nvmev_vdev->ns[nsid];

		if (!nvmev_ftl_process_io(ns, &req, &ret))
			return false;
	}
	if (ret.status == NVME_SC_SUCCESS &&
	    (cmd->common.opcode == nvme_cmd_read || cmd->common.opcode == nvme_cmd_write))
		*io_size = __cmd_io_size(&cmd->rw);

#ifdef PERF_DEBUG
	prev_clock2 = local_clock();
#endif

	__enqueue_io_req(sqid, sq->cqid, sq_entry, nsecs_start, &ret);

#ifdef PERF_DEBUG
	prev_clock3 = local_clock();
#endif

	__reclaim_completed_reqs();

#ifdef PERF_DEBUG
	prev_clock4 = local_clock();

	clock1 += (prev_clock2 - prev_clock);
	clock2 += (prev_clock3 - prev_clock2);
	clock3 += (prev_clock4 - prev_clock3);
	counter++;

	if (counter > 1000) {
		NVMEV_DEBUG("LAT: %llu, ENQ: %llu, CLN: %llu\n", clock1 / counter, clock2 / counter,
			    clock3 / counter);
		clock1 = 0;
		clock2 = 0;
		clock3 = 0;
		counter = 0;
	}
#endif
	return true;
}

int nvmev_proc_io_sq(int sqid, int new_db, int old_db)
{
	struct nvmev_submission_queue *sq = nvmev_vdev->sqes[sqid];
	int num_proc = new_db - old_db;
	int seq;
	int sq_entry = old_db;
	int latest_db;

	if (unlikely(!sq))
		return old_db;
	if (unlikely(num_proc < 0))
		num_proc += sq->queue_size;

	for (seq = 0; seq < num_proc; seq++) {
		size_t io_size;
		if (!__nvmev_proc_io(sqid, sq_entry, &io_size))
			break;

		if (++sq_entry == sq->queue_size) {
			sq_entry = 0;
		}
		sq->stat.nr_dispatched++;
		sq->stat.nr_in_flight++;
		sq->stat.total_io += io_size;
	}
	sq->stat.nr_dispatch++;
	sq->stat.max_nr_in_flight = max_t(int, sq->stat.max_nr_in_flight, sq->stat.nr_in_flight);

	latest_db = (old_db + seq) % sq->queue_size;
	return latest_db;
}

void nvmev_proc_io_cq(int cqid, int new_db, int old_db)
{
	struct nvmev_completion_queue *cq = nvmev_vdev->cqes[cqid];
	int i;
	for (i = old_db; i != new_db; i++) {
		if (i >= cq->queue_size) {
			i = -1;
			continue;
		}
		int sqid = cq_entry(i).sq_id;

		/* Should check the validity here since SPDK deletes SQ immediately
		 * before processing associated CQes */
		if (!nvmev_vdev->sqes[sqid]) continue;

		nvmev_vdev->sqes[sqid]->stat.nr_in_flight--;
	}

	cq->cq_tail = new_db - 1;
	if (new_db == -1)
		cq->cq_tail = cq->queue_size - 1;
}

static void __fill_cq_result(struct nvmev_io_work *w)
{
	int sqid = w->sqid;
	int cqid = w->cqid;
	int sq_entry = w->sq_entry;
	unsigned int command_id = w->command_id;
	unsigned int status = w->status;
	unsigned int result0 = w->result0;
	unsigned int result1 = w->result1;

	struct nvmev_completion_queue *cq = nvmev_vdev->cqes[cqid];
	struct nvme_completion *cqe;
	int cq_head;

	spin_lock(&cq->entry_lock);
	cq_head = cq->cq_head;
	cqe = &cq_entry(cq_head);

	cqe->command_id = command_id;
	cqe->sq_id = sqid;
	cqe->sq_head = sq_entry;
	cqe->status = cq->phase | (status << 1);
	cqe->result0 = result0;
	cqe->result1 = result1;

	if (++cq_head == cq->queue_size) {
		cq_head = 0;
		cq->phase = !cq->phase;
	}

	cq->cq_head = cq_head;
	cq->interrupt_ready = true;
	spin_unlock(&cq->entry_lock);
}

static int nvmev_io_worker(void *data)
{
	struct nvmev_io_worker *worker = (struct nvmev_io_worker *)data;
	static unsigned long last_io_time = 0;

#ifdef PERF_DEBUG
	static unsigned long long intr_clock[NR_MAX_IO_QUEUE + 1];
	static unsigned long long intr_counter[NR_MAX_IO_QUEUE + 1];

	unsigned long long prev_clock;
#endif

	NVMEV_INFO("%s started on cpu %d (node %d)\n", worker->thread_name, smp_processor_id(),
		   cpu_to_node(smp_processor_id()));

	while (!kthread_should_stop()) {
		unsigned long long curr_nsecs_wall = __get_wallclock();
		unsigned long long curr_nsecs_local = local_clock();
		long long delta = curr_nsecs_wall - curr_nsecs_local;

		volatile unsigned int curr = worker->io_seq;
		int qidx;

		while (curr != -1) {
			struct nvmev_io_work *w = &worker->work_queue[curr];
			unsigned long long curr_nsecs = local_clock() + delta;
			worker->latest_nsecs = curr_nsecs;

			if (w->is_completed == true) {
				curr = w->next;
				continue;
			}

			if (!w->is_internal && !w->latency_worker_started) {
				w->nsecs_copy_start = __get_wallclock();
				/* Flush and error completions have a zero-length copy phase. */
				w->nsecs_copy_done = w->nsecs_copy_start;
				w->latency_worker_started = true;
			}

			if (w->is_copied == false) {
				w->status = __do_perform_io(w->sqid, w->sq_entry);

				w->nsecs_copy_done = __get_wallclock();
				w->is_copied = true;
				last_io_time = jiffies;

				NVMEV_DEBUG_VERBOSE("%s: copied %u, %d %d %d\n", worker->thread_name, curr,
					    w->sqid, w->cqid, w->sq_entry);
			}

			if (w->nsecs_target <= curr_nsecs) {
				if (w->is_internal) {
					buffer_release((struct buffer *)w->write_buffer,
						       w->buffs_to_release);
				} else {
					__fill_cq_result(w);
					nvmev_latency_complete(w);
				}

				NVMEV_DEBUG_VERBOSE("%s: completed %u, %d %d %d\n", worker->thread_name, curr,
					    w->sqid, w->cqid, w->sq_entry);

#ifdef PERF_DEBUG
				if (!w->is_internal) {
					trace_printk("%llu %llu %llu %llu %llu %llu\n", w->nsecs_start,
						     w->nsecs_enqueue - w->nsecs_start,
						     w->nsecs_copy_start - w->nsecs_start,
						     w->nsecs_copy_done - w->nsecs_start,
						     w->nsecs_cq_filled - w->nsecs_start,
						     w->nsecs_target - w->nsecs_start);
				}
#endif
				mb(); /* Reclaimer shall see after here */
				w->is_completed = true;
			}

			curr = w->next;
		}

		for (qidx = 1; qidx <= nvmev_vdev->nr_cq; qidx++) {
			struct nvmev_completion_queue *cq = nvmev_vdev->cqes[qidx];

#ifdef CONFIG_NVMEV_IO_WORKER_BY_SQ
			if ((worker->id) != __get_io_worker(qidx))
				continue;
#endif
			if (cq == NULL || !cq->irq_enabled)
				continue;

			if (mutex_trylock(&cq->irq_lock)) {
				if (cq->interrupt_ready == true) {
#ifdef PERF_DEBUG
					prev_clock = local_clock();
#endif
					cq->interrupt_ready = false;
					nvmev_signal_irq(cq->irq_vector);

#ifdef PERF_DEBUG
					intr_clock[qidx] += (local_clock() - prev_clock);
					intr_counter[qidx]++;

					if (intr_counter[qidx] > 1000) {
						NVMEV_DEBUG("Intr %d: %llu\n", qidx,
							    intr_clock[qidx] / intr_counter[qidx]);
						intr_clock[qidx] = 0;
						intr_counter[qidx] = 0;
					}
#endif
				}
				mutex_unlock(&cq->irq_lock);
			}
		}
		if (CONFIG_NVMEVIRT_IDLE_TIMEOUT != 0 &&
		    time_after(jiffies, last_io_time + (CONFIG_NVMEVIRT_IDLE_TIMEOUT * HZ)))
			schedule_timeout_interruptible(1);
		else
			cond_resched();
	}

	return 0;
}

int NVMEV_IO_WORKER_INIT(struct nvmev_dev *nvmev_vdev)
{
	unsigned int i, worker_id;
	int err = -ENOMEM;

	nvmev_vdev->io_workers =
		kcalloc(nvmev_vdev->config.nr_io_workers, sizeof(struct nvmev_io_worker), GFP_KERNEL);
	if (!nvmev_vdev->io_workers)
		return -ENOMEM;
	nvmev_vdev->io_worker_turn = 0;

	for (worker_id = 0; worker_id < nvmev_vdev->config.nr_io_workers; worker_id++) {
		struct nvmev_io_worker *worker = &nvmev_vdev->io_workers[worker_id];

		/* Samples enlarge each slot; avoid high-order contiguous allocations. */
		worker->work_queue =
			kvcalloc(NR_MAX_PARALLEL_IO, sizeof(struct nvmev_io_work), GFP_KERNEL);
		if (!worker->work_queue)
			goto fail;
		for (i = 0; i < NR_MAX_PARALLEL_IO; i++) {
			worker->work_queue[i].next = i + 1;
			worker->work_queue[i].prev = i - 1;
		}
		worker->work_queue[NR_MAX_PARALLEL_IO - 1].next = -1;
		worker->id = worker_id;
		worker->free_seq = 0;
		worker->free_count = NR_MAX_PARALLEL_IO;
		worker->free_seq_end = NR_MAX_PARALLEL_IO - 1;
		worker->io_seq = -1;
		worker->io_seq_end = -1;

		snprintf(worker->thread_name, sizeof(worker->thread_name), "nvmev_io_worker_%d", worker_id);

		worker->task_struct = kthread_create(nvmev_io_worker, worker, "%s", worker->thread_name);
		if (IS_ERR(worker->task_struct)) {
			err = PTR_ERR(worker->task_struct);
			goto fail;
		}

		kthread_bind(worker->task_struct, nvmev_vdev->config.cpu_nr_io_workers[worker_id]);
		wake_up_process(worker->task_struct);
	}
	return 0;
fail:
	NVMEV_IO_WORKER_FINAL(nvmev_vdev);
	return err;
}

void NVMEV_IO_WORKER_FINAL(struct nvmev_dev *nvmev_vdev)
{
	unsigned int i;

	if (!nvmev_vdev->io_workers)
		return;
	for (i = 0; i < nvmev_vdev->config.nr_io_workers; i++) {
		struct nvmev_io_worker *worker = &nvmev_vdev->io_workers[i];

		if (!IS_ERR_OR_NULL(worker->task_struct)) {
			kthread_stop(worker->task_struct);
		}

		if (worker->work_queue) {
			unsigned int slot;
			for (slot = 0; slot < NR_MAX_PARALLEL_IO; slot++)
				nvmev_gc_free(&worker->work_queue[slot].gc.details);
		}
		kvfree(worker->work_queue);
	}

	kfree(nvmev_vdev->io_workers);
	nvmev_vdev->io_workers = NULL;
}
