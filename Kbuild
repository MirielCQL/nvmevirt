# The NAND model and FTL selection are defined in ssd_config.h.
obj-m := nvmev.o
nvmev-objs := main.o pci.o admin.o io.o dma.o \
              ssd.o ftl.o conv_ftl.o dftl.o leaftl.o haftl.o leaftl_group_log.o \
              pqueue/pqueue.o channel_model.o latency.o gc_log.o learnedftl.o

nvmev-$(CONFIG_X86_64) += learnedftl_model.o
CFLAGS_learnedftl_model.o += $(CC_FLAGS_FPU) -ffp-contract=off
