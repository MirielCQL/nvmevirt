/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _NVMEVIRT_FTL_H
#define _NVMEVIRT_FTL_H

#include <linux/types.h>
#ifdef __KERNEL__
#include <linux/math64.h>
#endif
#include "ssd_config.h"

#define NVMEV_FTL_CACHE_ENTRY_BYTES 8U

static inline u64 nvmev_dftl_logical_size(u64 physical_size)
{
	return div64_u64(physical_size * 100, (int)((1 + OP_AREA_PERCENT) * 100));
}

/* Use DFTL's exposed capacity even when another FTL reserves different OP. */
static inline u64 nvmev_ftl_cache_entries(u64 physical_size)
{
	u64 sectors = div_u64(nvmev_dftl_logical_size(physical_size), LBA_SIZE);
	u64 lpns = DIV_ROUND_UP_ULL(sectors, 4096 / LBA_SIZE);

	return div_u64(lpns, 10);
}

struct nvmev_ns;
struct nvmev_request;
struct nvmev_result;
struct proc_dir_entry;

struct nvmev_ftl_init_args {
	u32 id;
	u64 physical_size;
	void *mapped_addr;
	u32 cpu_nr_dispatcher;
};

struct nvmev_ftl_ops {
	const char *name;
	int (*init_namespace)(struct nvmev_ns *ns, const struct nvmev_ftl_init_args *args);
	void (*remove_namespace)(struct nvmev_ns *ns);
	/* false is allowed only before accepting or changing a host request. */
	bool (*proc_io_cmd)(struct nvmev_ns *ns, struct nvmev_request *req,
			    struct nvmev_result *ret);
	u32 max_internal_ops;
};

const struct nvmev_ftl_ops *nvmev_ftl_find_ops(const char *name);
int nvmev_ftl_init_namespace(struct nvmev_ns *ns, const struct nvmev_ftl_ops *ops,
			    const struct nvmev_ftl_init_args *args, struct proc_dir_entry *proc_root);
void nvmev_ftl_remove_namespace(struct nvmev_ns *ns);
bool nvmev_ftl_process_io(struct nvmev_ns *ns, struct nvmev_request *req,
			 struct nvmev_result *ret);
/* Includes the host work and the allocator's reserved sentinel. */
u32 nvmev_ftl_work_slots(struct nvmev_ns *namespaces, u32 nr_ns);

#endif
