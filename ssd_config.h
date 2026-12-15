// SPDX-License-Identifier: GPL-2.0-only

#ifndef _NVMEVIRT_SSD_CONFIG_H
#define _NVMEVIRT_SSD_CONFIG_H

/* NAND hardware model; the FTL algorithm is selected independently below. */
#define SAMSUNG_970PRO 1
#ifndef BASE_SSD
#define BASE_SSD SAMSUNG_970PRO
#endif
#if BASE_SSD != SAMSUNG_970PRO
#error "Only the SAMSUNG_970PRO NAND model is supported"
#endif

/* Change this value, rebuild, and reload nvmev.ko to select another FTL. */
#ifndef NVMEV_FTL_TYPE
#define NVMEV_FTL_TYPE "learnedftl"
#endif

#ifndef LEARNEDFTL_OP_PERCENT
#define LEARNEDFTL_OP_PERCENT 7U
#endif

/* Default prediction-error bound. The leaftl_gamma module parameter can override it. */
#ifndef LEAFTL_DEFAULT_GAMMA
#define LEAFTL_DEFAULT_GAMMA 16
#endif

/* LeaFTL uses one GMD slot per Group. The last Group may be partial. */
#ifndef LEAFTL_GROUP_LPNS
#define LEAFTL_GROUP_LPNS 256
#endif
#if LEAFTL_GROUP_LPNS <= 0
#error "LEAFTL_GROUP_LPNS must be positive"
#endif

/* Emit a LeaFTL Group snapshot for each closed latency interval. */
#ifndef LEAFTL_GROUP_LOG
#define LEAFTL_GROUP_LOG 1
#endif

/* LeaFTL-specific OP leaves room for Mapping Pages and their GC reserve. */
#ifndef LEAFTL_OP_PERCENT
#define LEAFTL_OP_PERCENT 8
#endif
#if LEAFTL_OP_PERCENT < 0 || LEAFTL_OP_PERCENT > 4294967295ULL
#error "LEAFTL_OP_PERCENT must be a nonnegative u32 integer percentage"
#endif

/* LeaFTL periodic Compaction policies; ignored by conv/dftl. OR the flags,
 * or use 0 to disable both. Capacity-driven Compaction remains mandatory. */
#define LEAFTL_COMPACT_GROUP_REQUESTS (1U << 0)
#define LEAFTL_COMPACT_PARTITION_BYTES (1U << 1)
#ifndef LEAFTL_COMPACTION_MODE
#define LEAFTL_COMPACTION_MODE LEAFTL_COMPACT_PARTITION_BYTES
#endif
#ifndef LEAFTL_GROUP_COMPACT_REQUESTS
#define LEAFTL_GROUP_COMPACT_REQUESTS 16ULL
#endif
#ifndef LEAFTL_PARTITION_COMPACT_BYTES
#define LEAFTL_PARTITION_COMPACT_BYTES (1ULL << 30) /* 1 GiB of host writes/part */
#endif
#if (LEAFTL_COMPACTION_MODE & ~(LEAFTL_COMPACT_GROUP_REQUESTS | LEAFTL_COMPACT_PARTITION_BYTES))
#error "Invalid LeaFTL Compaction policy bits"
#endif
#if LEAFTL_GROUP_COMPACT_REQUESTS <= 0 || LEAFTL_PARTITION_COMPACT_BYTES <= 0
#error "LeaFTL Compaction thresholds must be positive"
#endif

/* Cell modes used by the NAND timing model. */
#define CELL_MODE_SLC 1
#define CELL_MODE_MLC 2
#define CELL_MODE_TLC 3
#define CELL_MODE_QLC 4

#define NR_NAMESPACES 1

#define NS_CAPACITY_0 (0)
#define NS_CAPACITY_1 (0)
#define MDTS (6)
#define CELL_MODE (CELL_MODE_MLC)

#ifndef SSD_PARTITIONS
#define SSD_PARTITIONS (1)
#endif
#define NAND_CHANNELS (8)
#define LUNS_PER_NAND_CH (2)
#define PLNS_PER_LUN (1)
#define FLASH_PAGE_SIZE KB(32)
#define ONESHOT_PAGE_SIZE (FLASH_PAGE_SIZE * 1)
#define BLKS_PER_PLN (8192)
#define BLK_SIZE (0) /*BLKS_PER_PLN should not be 0 */
static_assert((ONESHOT_PAGE_SIZE % FLASH_PAGE_SIZE) == 0);

#define MAX_CH_XFER_SIZE KB(16) /* to overlap with pcie transfer */
#define WRITE_UNIT_SIZE (512)   

#define NAND_CHANNEL_BANDWIDTH (800ull) //MB/s
#define PCIE_BANDWIDTH (3360ull) //MB/s

#define NAND_4KB_READ_LATENCY_LSB (35760 - 6000) //ns
#define NAND_4KB_READ_LATENCY_MSB (35760 + 6000) //ns
#define NAND_4KB_READ_LATENCY_CSB (0) //not used
#define NAND_READ_LATENCY_LSB (36013 - 6000)
#define NAND_READ_LATENCY_MSB (36013 + 6000)
#define NAND_READ_LATENCY_CSB (0) //not used
#define NAND_PROG_LATENCY (185000)
#define NAND_ERASE_LATENCY (0)

#define FW_4KB_READ_LATENCY (21500)
#define FW_READ_LATENCY (30490)
#define FW_WBUF_LATENCY0 (4000)
#define FW_WBUF_LATENCY1 (460)
#define FW_CH_XFER_LATENCY (0)
#define OP_AREA_PERCENT (0.07)

#define GLOBAL_WB_SIZE (NAND_CHANNELS * LUNS_PER_NAND_CH * ONESHOT_PAGE_SIZE * 2)
#define WRITE_EARLY_COMPLETION 1

/* Request-driven latency reporting interval, in CPU-clock nanoseconds. */
#define LATENCY_INTERVAL_NS 1000000000ULL

#define LBA_BITS (9)
#define LBA_SIZE (1 << LBA_BITS)

#define NS_CAPACITY(ns) ((uint64_t)((ns) == 0 ? NS_CAPACITY_0 : NS_CAPACITY_1))

/* Still only support NR_NAMESPACES <= 2 */
static_assert(NR_NAMESPACES <= 2);

#endif
