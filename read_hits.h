/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _NVMEV_READ_HITS_H
#define _NVMEV_READ_HITS_H

/* An unaligned transfer can touch one more 4 KiB LPN than its byte length. */
#define NVMEV_MAX_READ_LPNS (((PAGE_SIZE << MDTS) / 4096) + 1)

struct nvmev_read_hits {
	u64 first_lpn;
	u32 ns_index;
	u32 read_lpns;
	u32 dram_hits;
	/* DFTL data NAND reads and reads whose entire mapping was cached. */
	u32 flash_data_reads;
	u32 flash_data_mapping_hits;
	/* LeaFTL only. Bits are indexed by namespace LPN relative to first_lpn. */
	u8 model_hits[(NVMEV_MAX_READ_LPNS + 7) / 8];
};

static inline void nvmev_model_hit_set(struct nvmev_read_hits *hits, u32 offset)
{
	hits->model_hits[offset / 8] |= 1U << (offset % 8);
}

static inline bool nvmev_model_hit_test(const struct nvmev_read_hits *hits, u32 offset)
{
	return hits->model_hits[offset / 8] & (1U << (offset % 8));
}

#endif
