// SPDX-License-Identifier: GPL-2.0-only
#include <linux/overflow.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/version.h>
#include <linux/vmalloc.h>

#include "nvmev.h"
#include "ftl.h"
#include "conv_ftl.h"
#include "dftl.h"
#include "haftl.h"

extern const struct nvmev_ftl_ops nvmev_learnedftl_ops;

#define SECTORS_PER_LPN (4096 / LBA_SIZE)

static const struct nvmev_ftl_ops * const ftl_registry[] = {
	&nvmev_conv_ops,
	&nvmev_dftl_ops,
	&nvmev_leaftl_ops,
	&nvmev_haftl_ops,
	&nvmev_learnedftl_ops,
};

static const struct nvmev_lpn_access *lpn_access_proc_data(struct seq_file *m)
{
#if LINUX_VERSION_CODE < KERNEL_VERSION(5, 17, 0)
	return PDE_DATA(file_inode(m->file));
#else
	return pde_data(file_inode(m->file));
#endif
}

static void *lpn_access_start(struct seq_file *m, loff_t *pos)
{
	const struct nvmev_lpn_access *access = lpn_access_proc_data(m);

	if (!*pos)
		return SEQ_START_TOKEN;
	return (u64)*pos <= access->nr_lpns ? pos : NULL;
}

static void *lpn_access_next(struct seq_file *m, void *v, loff_t *pos)
{
	++*pos;
	return lpn_access_start(m, pos);
}

static void lpn_access_stop(struct seq_file *m, void *v)
{
}

static int lpn_access_show(struct seq_file *m, void *v)
{
	const struct nvmev_lpn_access *access = lpn_access_proc_data(m);
	u64 lpn;
	u32 reads, writes;

	if (v == SEQ_START_TOKEN) {
		seq_printf(m, "# read_overflow=%u write_overflow=%u\n",
			   READ_ONCE(access->read_overflow), READ_ONCE(access->write_overflow));
		seq_puts(m, "lpn,read_count,write_count\n");
		return 0;
	}

	lpn = *(loff_t *)v - 1;
	reads = READ_ONCE(access->reads[lpn]);
	writes = READ_ONCE(access->writes[lpn]);
	if (reads || writes)
		seq_printf(m, "%llu,%u,%u\n", lpn, reads, writes);
	return 0;
}

static const struct seq_operations lpn_access_seq_ops = {
	.start = lpn_access_start,
	.next = lpn_access_next,
	.stop = lpn_access_stop,
	.show = lpn_access_show,
};

static int lpn_access_init(struct nvmev_ns *ns, struct proc_dir_entry *parent)
{
	struct nvmev_lpn_access *access = &ns->lpn_access;
	char name[32];

	access->nr_lpns = DIV_ROUND_UP_ULL(BYTE_TO_LBA(ns->size), SECTORS_PER_LPN);
	if (access->nr_lpns > SIZE_MAX / sizeof(*access->reads))
		return -EOVERFLOW;
	access->reads = kvcalloc(access->nr_lpns, sizeof(*access->reads), GFP_KERNEL);
	if (!access->reads)
		return -ENOMEM;
	access->writes = kvcalloc(access->nr_lpns, sizeof(*access->writes), GFP_KERNEL);
	if (!access->writes)
		return -ENOMEM;

	snprintf(name, sizeof(name), "lpn_access_ns%u", ns->id + 1);
	access->proc = proc_create_seq_data(name, 0444, parent, &lpn_access_seq_ops, access);
	return access->proc ? 0 : -ENOMEM;
}

static void lpn_access_remove(struct nvmev_lpn_access *access)
{
	/* Remove the proc entry and finish in-flight reads before freeing the tables. */
	if (access->proc)
		proc_remove(access->proc);
	kvfree(access->writes);
	kvfree(access->reads);
}

static void lpn_access_count(struct nvmev_ns *ns, const struct nvme_command *cmd)
{
	struct nvmev_lpn_access *access = &ns->lpn_access;
	u64 slba, nlb, capacity, lpn, last;
	u32 *counts;
	bool *overflow;

	switch (cmd->common.opcode) {
	case nvme_cmd_read:
		counts = access->reads;
		overflow = &access->read_overflow;
		break;
	case nvme_cmd_write:
		counts = access->writes;
		overflow = &access->write_overflow;
		break;
	default:
		return;
	}

	slba = le64_to_cpu(cmd->rw.slba);
	nlb = (u64)le16_to_cpu(cmd->rw.length) + 1;
	capacity = BYTE_TO_LBA(ns->size);
	if (slba >= capacity || nlb > capacity - slba)
		return;
	last = (slba + nlb - 1) / SECTORS_PER_LPN;
	/* The dispatcher is the only writer. Proc readers sample individual counters. */
	for (lpn = slba / SECTORS_PER_LPN; lpn <= last; lpn++) {
		u32 count = READ_ONCE(counts[lpn]);

		if (unlikely(count == U32_MAX))
			WRITE_ONCE(*overflow, true);
		else
			WRITE_ONCE(counts[lpn], count + 1);
	}
}

const struct nvmev_ftl_ops *nvmev_ftl_find_ops(const char *name)
{
	const struct nvmev_ftl_ops *selected = NULL;
	size_t i, j;

	for (i = 0; i < ARRAY_SIZE(ftl_registry); i++) {
		const struct nvmev_ftl_ops *ops = ftl_registry[i];

		if (!ops || !ops->name || !*ops->name || !ops->init_namespace ||
		    !ops->remove_namespace || !ops->proc_io_cmd ||
		    ops->max_internal_ops > NR_MAX_PARALLEL_IO - 2)
			return NULL;
		for (j = 0; j < i; j++)
			if (!strcmp(ops->name, ftl_registry[j]->name))
				return NULL;
		if (name && !strcmp(name, ops->name))
			selected = ops;
	}
	if (!selected) {
		NVMEV_ERROR("Unknown FTL '%s'; supported FTLs:\n", name ? name : "(null)");
		for (i = 0; i < ARRAY_SIZE(ftl_registry); i++)
			NVMEV_ERROR("  %s\n", ftl_registry[i]->name);
	}
	return selected;
}

int nvmev_ftl_init_namespace(struct nvmev_ns *ns, const struct nvmev_ftl_ops *ops,
			    const struct nvmev_ftl_init_args *args, struct proc_dir_entry *proc_root)
{
	int err;

	if (!ns || ns->ftl_ops || !ops || !ops->init_namespace ||
	    !ops->remove_namespace || !ops->proc_io_cmd || !proc_root || !args || !args->mapped_addr ||
	    !args->physical_size || args->physical_size > U64_MAX / 100 ||
	    (int)((1 + OP_AREA_PERCENT) * 100) < 100)
		return -EINVAL;
	err = ops->init_namespace(ns, args);
	if (err) {
		/* The implementation has already unwound its partial construction. */
		memset(ns, 0, sizeof(*ns));
		return err;
	}
	if (!ns->ftls || !ns->nr_parts || !ns->size || ns->size > args->physical_size ||
	    ns->mapped != args->mapped_addr || ns->id != args->id ||
	    ns->csi != NVME_CSI_NVM) {
		err = -EINVAL;
		goto remove_ftl;
	}
	err = lpn_access_init(ns, proc_root);
	if (err) {
		lpn_access_remove(&ns->lpn_access);
		goto remove_ftl;
	}

	ns->ftl_ops = ops;
	return 0;

remove_ftl:
	ops->remove_namespace(ns);
	memset(ns, 0, sizeof(*ns));
	return err;
}

void nvmev_ftl_remove_namespace(struct nvmev_ns *ns)
{
	if (!ns || !ns->ftl_ops)
		return;
	lpn_access_remove(&ns->lpn_access);
	ns->ftl_ops->remove_namespace(ns);
	memset(ns, 0, sizeof(*ns));
}

bool nvmev_ftl_process_io(struct nvmev_ns *ns, struct nvmev_request *req,
			 struct nvmev_result *ret)
{
	bool accepted;

	if (unlikely(!ns->ftl_ops)) {
		ret->status = NVME_SC_INTERNAL;
		return true;
	}
	nvmev_gc_namespace(ns->id);
	accepted = ns->ftl_ops->proc_io_cmd(ns, req, ret);
	if (accepted) {
		nvmev_gc_host(ns, req->cmd, ret->status == NVME_SC_SUCCESS);
		if (ret->status == NVME_SC_SUCCESS)
			lpn_access_count(ns, req->cmd);
	}
	return accepted;
}

u32 nvmev_ftl_work_slots(struct nvmev_ns *namespaces, u32 nr_ns)
{
	u32 slots = 2, i; /* host completion + free-list sentinel */

	for (i = 0; i < nr_ns; i++) {
		if (!namespaces[i].ftl_ops ||
		    check_add_overflow(slots, namespaces[i].ftl_ops->max_internal_ops, &slots))
			return U32_MAX;
	}
	return slots;
}
