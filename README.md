# NVMeVirt

## Introduction

This tree provides a conventional NVMe SSD with the original page-mapped
FTL (`conv`), a demand-mapped translation-page cache (`dftl`), or bounded-error integer
learned mapping (`leaftl`, the default),
using the Samsung 970 PRO NAND model. It exposes a virtual PCI NVMe block
device backed by reserved RAM, with page mapping, garbage collection, NAND
latencies, channel bandwidth, PCIe bandwidth, and a shared write buffer.

The NVM/Optane, ZNS, and KV implementations have been removed. The standard
NVMe **NVM command set** remains necessary for conventional block-device I/O;
its name does not refer to the removed Optane device model.

See [the conv_ssd static review](docs/conv_ssd_review.md) for the read/write paths,
fixes made during reduction, and remaining model limitations.
See [the DFTL implementation review](docs/dftl_static_review.md) for mapping-page
addressing, cache/GC commit ordering, and the limits of static verification.
See [the LeaFTL implementation review](docs/leaftl_static_review.md) for the
PLR models, Group caching, shared-space mapping-page GC, tests, and limits.
Further details on the design and implementation of NVMeVirt can be found in the following papers.
- [NVMeVirt: A Versatile Software-defined Virtual NVMe Device (FAST 2023)](https://www.usenix.org/conference/fast23/presentation/kim-sang-hoon)
- [Empowering Storage Systems Research with NVMeVirt: A Comprehensive NVMe Device Emulator (Transactions on Storage 2023)](https://dl.acm.org/doi/full/10.1145/3625006)

Please feel free to contact us at [nvmevirt@gmail.com](mailto:nvmevirt@gmail.com) if you have any questions or suggestions. Also you can raise an issue anytime for bug reports or discussions.

We encourage you to cite our paper at FAST 2023 as follows:
```
@InProceedings{NVMeVirt:FAST23,
  author = {Sang-Hoon Kim and Jaehoon Shim and Euidong Lee and Seongyeop Jeong and Ilkueon Kang and Jin-Soo Kim},
  title = {{NVMeVirt}: A Versatile Software-defined Virtual {NVMe} Device},
  booktitle = {Proceedings of the 21st USENIX Conference on File and Storage Technologies (USENIX FAST)},
  address = {Santa Clara, CA},
  month = {February},
  year = {2023},
}
```


## Installation

### Linux kernel requirement

The recommended Linux kernel version is v5.15.x and higher (tested on Linux vanilla kernel v5.15.37 and Ubuntu kernel v5.15.0-58-generic).

### Reserving physical memory

A part of the main memory should be reserved for the storage of the emulated NVMe device. To reserve a chunk of physical memory, add the following option to `GRUB_CMDLINE_LINUX` in `/etc/default/grub` as follows:

```bash
GRUB_CMDLINE_LINUX="memmap=16G\\\$12G isolcpus=7,8"
```

This example reserves 16 GiB of physical RAM in the range [12 GiB, 28 GiB). The range must be backed by available physical RAM. Preserve any other required kernel options when editing GRUB. The CPU examples below use CPU 7 for the dispatcher and CPU 8 for the I/O worker.

After changing the `/etc/default/grub` file, you are required to run the following commands to update `grub` and reboot your system.

```bash
$ sudo update-grub
$ sudo reboot
```

### Reserved RAM and visible device capacity

The first 1 MiB of the reservation is set aside for controller BAR/doorbell/MSI-X
space. The remainder is the RAM backend containing actual namespace data.
FTL mapping tables, NAND state, queue bookkeeping, and timing structures use
additional normal kernel memory allocated with `kmalloc`/`vmalloc`.

With a 16 GiB reservation, `conv` and `dftl` use `OP_AREA_PERCENT=0.07` and expose
**16,054,972,416 bytes (14.9524 GiB)**. LeaFTL defaults to `LEAFTL_OP_PERCENT=8`
and exposes **15,906,315,264 bytes (14.8139 GiB)**. Capacity excludes the controller
area and is rounded down to whole 512-byte LBAs.

### Compiling `nvmevirt`

Please download the latest version of `nvmevirt` from Github:

```bash
$ git clone https://github.com/snu-csl/nvmevirt
```

`nvmevirt` is implemented as a Linux kernel module. Thus, the kernel headers should be installed in the `/lib/modules/$(shell uname -r)` directory to compile `nvmevirt`.

`Kbuild` compiles the four FTL implementations and their common `ftl_ops` interface.
`ssd_config.h` defaults `BASE_SSD` to `SAMSUNG_970PRO` and contains the device
geometry and performance parameters. Definitions for other models are rejected.

Choose the FTL by changing just this line in `ssd_config.h`:

```c
#define NVMEV_FTL_TYPE "leaftl" /* Also supports "learnedftl", "dftl", and "conv". */
```

Rebuild with `make W=1`, stop using the test device, unload the old module, and
load the newly built module with the usual reserved-memory/CPU arguments.
The FTL algorithm is selected at build time; there is no online format conversion.

DFTL, LeaFTL, and LearnedFTL share a simulated DRAM budget of one 8-byte slot
per ten logical pages exposed by DFTL for the same physical reservation.

LearnedFTL uses 512-entry translation pages and groups of 64 translation pages.
The budget reserves 1 MiB per namespace for 8192 models at 128 bytes each, or
128 bytes per TP if more model slots are needed. Each partition uses its
remaining budget for 8-byte CMT entries. A partition needs room for at least
one CMT entry after the model charge. Data GC sorts the live LPNs before migrating
them and trains per-TP models on the resulting addresses. The floating-point
model requires x86-64. See the [log formats](result/README.md) for
`gc_learnedFTL.txt` and read `/proc/nvmev/learnedftl_ns1_part0` for live counters.
Run `./tests/run_learnedftl.sh` for the userspace regression.

DFTL uses a TP-level LRU cache sized by the number of whole translation pages
that fit in each partition's share. GTD and cache descriptors are simulator
metadata outside the modeled CMT budget. Translation payloads/OOB live in the invisible RAM-backend
tail; reverse mappings and NAND simulator state are accounted separately.
The current implementation requires one plane per LUN, equal sensing/program
page sizes, and a power-of-two program group. It rejects layouts without enough
cache, translation backing, or independent DATA/TRANS GC reserves. The 16 GiB
example above meets the conservative capacity constraints; smaller test devices
may need explicitly adjusted NAND geometry.

LeaFTL charges each resident segment one 8-byte slot from the shared namespace
budget. It loads and evicts whole Groups, so some slots can remain unused.
`LEAFTL_GROUP_LPNS` sets a fixed Group size, defaulting to
256 LPNs. Each partition allocates one GMD slot per Group, including a partial
final Group if needed. With the 16 GiB single-partition defaults this gives
15,170 Groups. To override the size, run `make W=1 KCFLAGS=-DLEAFTL_GROUP_LPNS=512`.
The LeaFTL-only OP default of 8% fits the Mapping Pages and GC reserve for the
smaller Groups. Use `LEAFTL_OP_PERCENT` to tune it for other layouts. New exact
records override compacted PLR segments. Models cover at most 256 LPNs and use
membership bitmaps. Approximate lookups verify valid LPN/rmap matches within the
configured PPN error window and charge NAND reads for OOB verification. Mapping
pages and data share the USER/GC write pointers and physical line pool. Host data
still uses the original logical RAM backing; nonresident Group objects remain in
Linux memory for this functional simulation.

Before submitting each USER data program unit, LeaFTL assigns the pending
live LPNs in ascending order to that unit's valid physical slots and updates
both mappings. Padding and superseded slots stay in place. Compaction uses
the resulting PPNs. The reorder adds CPU work but submits the same NAND
program command with the same size and timing dependencies.

LeaFTL Compaction has two independent compile-time policies in `ssd_config.h`:
`LEAFTL_COMPACTION_MODE=1` rebuilds each Group every 16 host write requests;
`=2` rebuilds all nonempty Groups in each partition every 1 GiB of host writes.
The default is `=2`. Use `=3` for both or `=0` for neither. Page/cache capacity protection remains active.
The request and byte thresholds are configurable separately. See
[Compaction configuration and accounting](docs/leaftl_compaction.md) for counting,
nonresident Groups, overlapping triggers, and regression coverage.

LeaFTL NAND submission now uses explicit dependency times and per-program-unit
program/read/erase readiness, while `ssd_advance_nand()` retains LUN/channel
resource scheduling. Mapping-page sealing and padding rules are unchanged.
See [the parallel scheduling change](docs/leaftl_nand_parallel.md). This revision
has not been compiled or tested; rebuild the module before using the new defaults.

LeaFTL's default prediction-error bound is `16` (valid range `0..65535`). To build
with a different default, run `make W=1 KCFLAGS=-DLEAFTL_DEFAULT_GAMMA=32`.
The read-only module parameter `leaftl_gamma` can override this default at load
time. Each Group must
fit one flash/program page; layouts whose worst-case exact format is too large,
or whose physical space cannot hold data, mapping pages and GC reserves, are
rejected. The current NAND geometry requires equal sensing/program page sizes.

`DFTL_VERIFY_ON_FLUSH=1` checks DFTL mappings; `LEA_VERIFY_ON_FLUSH=1` checks LeaFTL
mappings, cache accounting, GMD/rmap, and physical page/line state after Flush/FUA.
Both default to 0. For example, build with
`make W=1 KCFLAGS=-DLEA_VERIFY_ON_FLUSH=1` to enable the LeaFTL checker.
Run `./tests/run_leaftl.sh` for the userspace FTL regression with ASan/UBSan and
mock NAND timing. Kernel-device I/O and fio verification remain separate tests.

The defaults use 1 FTL partition, 8 NAND channels, 2 LUNs per channel,
4 KiB mapping units, 32 KiB flash pages, 512-byte LBAs, and `MDTS=6` (256 KiB
maximum request size with 4 KiB host pages).

The read-only module parameter `read_from_write_buffer` applies to all FTLs.
The default, `1`, lets a host read use buffered data before its NAND program
completes. Pass `read_from_write_buffer=0` when loading the module to require a
NAND data read for mapped pages. A read of an unsubmitted host program unit in
this mode first submits that unit. Module unload reports per-partition totals
for buffered read pages, data NAND read commands, metadata/OOB read commands,
GC read commands and host data padding bytes in the kernel log.

The former `read_time`, `read_delay`, `read_trailing`, `write_time`,
`write_delay`, `write_trailing`, `nr_io_units`, and `io_unit_shift` module
parameters and their `/proc/nvmev/` controls have been removed. They belonged
to the simple NVM timing model and did not configure conventional SSD timing.
Use `ssd_config.h` to configure the conventional model. `/proc/nvmev/stat`
and `/proc/nvmev/debug` remain available.

Build the kernel module by running the `make` command in the `nvmevirt` source directory.
```bash
$ make
make -C /lib/modules/5.15.37/build M=/path/to/nvmev modules
make[1]: Entering directory '/path/to/linux-5.15.37'
  CC [M]  /path/to/nvmev/main.o
  CC [M]  /path/to/nvmev/pci.o
  CC [M]  /path/to/nvmev/admin.o
  CC [M]  /path/to/nvmev/io.o
  CC [M]  /path/to/nvmev/dma.o
  CC [M]  /path/to/nvmev/simple_ftl.o
  LD [M]  /path/to/nvmev/nvmev.o
  MODPOST /path/to/nvmev/Module.symvers
  CC [M]  /path/to/nvmev/nvmev.mod.o
  LD [M]  /path/to/nvmev/nvmev.ko
  BTF [M] /path/to/nvmev/nvmev.ko
make[1]: Leaving directory '/path/to/linux-5.15.37'
$
```

### GC measurements

The five FTLs export `gc_interval.csv` by default. The key is the host completion
interval, namespace, partition and triggering opcode (read, write or flush).
Counters are totals. For a request spanning multiple partitions, each participating
partition counts one request and only its share of the successful host write bytes.
A broadcast flush counts once per participating partition. Module removal writes the
last, possibly short interval with `partial=1`. The legacy latency files still
contain only closed intervals.

* `gc_events` counts successfully collected victims or batches. `reclaimed_lines`
  counts the individual lines. Failed selected-victim events retain their NAND
  work and increment `gc_failures`. Unsuccessful victim selection has no event.
* `moved_data_bytes` and `moved_mapping_bytes` count relocated payload.
  `net_reclaimed_bytes` measures usable space gained, accounting for destination
  space and padding. NAND counters count issued GC-tagged commands, including
  zero-time erase commands.
* `gc_blocking_ns` measures the advance of the triggering request's blocking
  cursor during selected-victim GC, after any pre-existing ready time. The outer
  event includes nested GC waits once. Conv exposes no such cursor. A bucket
  containing unmeasured events has an empty duration and a positive
  `unknown_blocking_events`. Later requests can experience additional LUN queuing.
* The read rows distinguish LeaFTL/HAFTL Group hits, mapping reads and OOB reads,
  and LearnedFTL entry hits, attempted/successful predictions and fallback reads.
  Training samples are attributed to the request that triggered training.
* `gc_log_events=1` also enables `gc_events.csv`. Rows include event and parent
  IDs, triggering request ID, victim IDs, modeled times in ns and completion
  status. Event rows follow host completion intervals. Allocation losses appear
  in `dropped_details`. `gc_log=0` disables both new measurements.

`pythonplot/plot_motiv_msr.py` writes `gc_by_cycle.csv` for archives containing the new counters.
It preserves Flush, unmatched closed intervals (`outside`) and the final partial
interval separately. Ratios use summed counters, with undefined ratios left empty.
The standalone `gc_summary.py CASE... --output FILE` produces the same table.
Full-run reconciliation with Conv and LearnedFTL includes the partial interval.

On a reserved test host with NVMeVirt unloaded, `nvmev.sh --gc-compare` accepts
the same memory and CPU arguments as the normal runner. It creates fresh LeaFTL
and LearnedFTL cases for ten 30-second random write/read cycles, then repeats a
fixed-volume workload with GC instrumentation on and off. The fixed workload writes
5 GiB in cycle one and 256 MiB in each subsequent cycle, and reads 256 MiB every
cycle. Seeds and address ranges match between algorithms. Results appear in
`analysis/motiv/<run>/gc_compare/{gc_by_cycle,fio_by_cycle}.csv`. The fio table
contains per-phase throughput, mean and P99 latency for comparing logging overhead.

### Using `nvmevirt`

`nvmevirt` emulates a conventional SSD by default. Load the kernel module as follows:

```bash
$ sudo insmod ./nvmev.ko \
  memmap_start=12G \
  memmap_size=16G \
  cpus=7,8
```

In the above example, `memmap_start` and `memmap_size` indicate the physical start address and the size of the reserved memory, respectively. Those values should match the configurations specified in the `/etc/default/grub` file shown earlier. In addition, the `cpus` option specifies the id of cores on which I/O dispatcher and I/O worker threads run. You have to specify at least two cores for this purpose: one for the I/O dispatcher thread, and one or more cores for the I/O worker thread(s).

It is highly recommended to use the `isolcpus` Linux command-line configuration to avoid schedulers putting tasks on the CPUs that NVMeVirt uses:

```bash
GRUB_CMDLINE_LINUX="memmap=16G\\\$12G isolcpus=7,8"
```

When you are successfully load the `nvmevirt` module, you can see something like these from the system message.

```log
$ sudo dmesg
[  144.812917] nvme nvme0: pci function 0001:10:00.0
[  144.812975] NVMeVirt: Successfully created virtual PCI bus (node 1)
[  144.813911] NVMeVirt: nvmev_proc_io_0 started on cpu 8 (node 1)
[  144.813972] NVMeVirt: Successfully created Virtual NVMe device
[  144.814032] NVMeVirt: nvmev_dispatcher started on cpu 7 (node 1)
[  144.822075] nvme nvme0: 48/0/0 default/read/poll queues
```

If you encounter a kernel panic in `__pci_enable_msix()` or in `nvme_hwmon_init()` during `insmod`, it is because the current implementation of `nvmevirt` is not compatible with IOMMU. In this case, you can either turn off Intel VT-d or IOMMU in BIOS, or disable the interrupt remapping using the grub option as shown below:

```bash
GRUB_CMDLINE_LINUX="memmap=16G\\\$12G intremap=off"
```

Now the emulated `nvmevirt` device is ready to be used as shown below. The actual device number (`/dev/nvme0`) can vary depending on the number of real NVMe devices in your system.


```bash
$ ls -l /dev/nvme*
crw------- 1 root root 242, 0 Feb 22 14:13 /dev/nvme0
brw-rw---- 1 root disk 259, 5 Feb 22 14:13 /dev/nvme0n1
```

## Contributing
When contributing to this repository, please first discuss the change you wish to make via [issues](https://github.com/snu-csl/nvmevirt/issues) or email(nvmevirt@gmail.com) before making a change.

### Pull Requests
1. Create a personal fork of the project on Github.
2. Clone the fork on your local machine.
3. Implement/fix your feature, comment your code.
4. Follow the code style of this project, including indentation.
5. Run tests using [nvmev-evaluation](https://github.com/snu-csl/nvmev-evaluation).
6. From your fork open a pull request in our `main` branch!
7. Please wait for the maintainer's review.


## License

NVMeVirt is offered under the terms of the GNU General Public License version 2 as published by the Free Software Foundation. More information about this license can be found [here](https://www.gnu.org/licenses/old-licenses/gpl-2.0.en.html).

Priority queue implementation [`pqueue/`](pqueue/) is offered under the terms of the BSD 2-clause license (GPL-compatible). (Copyright (c) 2014, Volkan Yazıcı <volkan.yazici@gmail.com>. All rights reserved.)


