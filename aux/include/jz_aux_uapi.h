#ifndef _JZ_AUX_UAPI_H_
#define _JZ_AUX_UAPI_H_

#ifdef __KERNEL__
#include <linux/types.h>
#include <linux/ioctl.h>
#else
#include <stdint.h>
#include <sys/ioctl.h>
#endif

#define JZ_AUX_DEV_PATH "/dev/jz_aux"

/* Physical bases on JZ4760B */
#define JZ_AUX_PHYS_GP0    0x13210000U /* AHB1-local 2D-DMA (TCSM0 <-> TCSM1) */
#define JZ_AUX_PHYS_GP1    0x13220000U /* Bidirectional 2D-DMA (DDR2 <-> TCSM1) */
#define JZ_AUX_PHYS_VPUTLB 0x13240000U /* 8-entry AHB1->AHB0 VPU TLB */
#define JZ_AUX_PHYS_CTRL   0x132A0000U
#define JZ_AUX_PHYS_TCSM0  0x132B0000U
#define JZ_AUX_PHYS_TCSM1  0x132C0000U
#define JZ_AUX_PHYS_SRAM   0x132D0000U

/* AUX-core address space */
#define JZ_AUX_VA_GP0      0x13210000U
#define JZ_AUX_VA_GP1      0x13220000U
#define JZ_AUX_VA_VPUTLB   0x13240000U
#define JZ_AUX_VA_TCSM1    0xF4000000U
#define JZ_AUX_VA_TCSM0    0x132B0000U
#define JZ_AUX_VA_SRAM     0x132D0000U
#define JZ_AUX_VA_CTRL     0x132A0000U

/* mmap() byte offsets into /dev/jz_aux */
#define JZ_AUX_MMAP_TCSM0  0x00000U    /* 16 KB (0x4000) */
#define JZ_AUX_MMAP_TCSM1  0x10000U    /* 32 KB (0x8000) */
#define JZ_AUX_MMAP_SRAM   0x20000U    /* probed SRAM (12 KB) */
#define JZ_AUX_MMAP_CTRL   0x30000U    /* 4 KB AUX MMIO */

/* Contiguous DDR2 DMA buffer mmap slots (up to 4 buffers, max 4 MB each) */
#define JZ_AUX_MAX_DMA_BUFS    4U
#define JZ_AUX_MMAP_DMA_BASE   0x10000000U
#define JZ_AUX_MMAP_DMA_STRIDE 0x01000000U /* 16 MB offset spacing per slot */
#define JZ_AUX_MMAP_DMA(slot)  (JZ_AUX_MMAP_DMA_BASE + ((uint32_t)(slot) * JZ_AUX_MMAP_DMA_STRIDE))

#define JZ_AUX_TCSM0_SIZE  0x4000U     /* 16 KB */
#define JZ_AUX_TCSM1_SIZE  0x8000U     /* 32 KB (JZ4760B physical; 0x8000 mirrors 0x0000) */

/* DMA allocation flags */
#define JZ_AUX_DMA_CACHED   0U         /* Normal L1-cached userspace mapping (use DMA_SYNC) */
#define JZ_AUX_DMA_UNCACHED (1U << 0)  /* Uncached coherent mapping (no cache sync needed) */

/* DMA cache sync directions */
#define JZ_AUX_SYNC_TO_DEV  1U         /* Main CPU -> DDR2 (writeback dirty L1 lines for DMAGP1 read) */
#define JZ_AUX_SYNC_TO_CPU  2U         /* DDR2 -> Main CPU (invalidate stale L1 lines after DMAGP1 write) */
#define JZ_AUX_SYNC_BOTH    3U         /* Writeback + invalidate */

struct jz_aux_info {
	uint32_t hclk_mhz;
	uint32_t cclk_mhz;
	uint32_t tcsm0_size;
	uint32_t tcsm1_size;
	uint32_t sram_size;
	uint32_t sram_bitmap; /* bit N = 4KB page N of 0x132D0000 is R/W */
};

struct jz_aux_load_req {
	uint32_t fw_ptr;      /* userspace pointer to flat binary loaded at 0xF4000000 */
	uint32_t fw_size;     /* bytes (<= 32 KB) */
	uint32_t clear_tcsm0; /* non-zero: zero 16 KB TCSM0 before start */
	uint32_t auto_start;  /* non-zero: immediately release AUX reset after load */
};

struct jz_aux_status {
	uint32_t ctrl;
	uint32_t aux_msg;
	uint32_t core_msg;
};

struct jz_aux_dma_alloc {
	uint32_t size;        /* in: requested bytes (4 KB .. 4 MB) */
	uint32_t flags;       /* in: JZ_AUX_DMA_CACHED or JZ_AUX_DMA_UNCACHED */
	uint32_t slot;        /* out: allocated slot index (0 .. JZ_AUX_MAX_DMA_BUFS-1) */
	uint32_t phys_addr;   /* out: DDR2 physical address for DMAGP1 */
	uint32_t alloc_size;  /* out: actual page-aligned size (bytes) */
	uint32_t mmap_offset; /* out: byte offset to pass to mmap(/dev/jz_aux) */
};

struct jz_aux_dma_sync {
	uint32_t slot;        /* in: DMA slot index */
	uint32_t offset;      /* in: byte offset within buffer */
	uint32_t size;        /* in: byte count (0 = entire buffer) */
	uint32_t dir;         /* in: JZ_AUX_SYNC_TO_DEV / TO_CPU / BOTH */
};

/* Zero-copy scatter-gather page pinning for large read-only mmap buffers (e.g. 64 MB LLM weights).
 * Pins 4 KB userspace pages via get_user_pages(), flushes dirty L1 lines to DDR2 once, and
 * returns each page's physical DDR2 address (< 0x10000000, identity-mapped by VPUTLB) so AUX
 * can pull directly from arbitrary userspace memory via linked DMAGP1 descriptors! */
struct jz_aux_pin_pages {
	uint32_t user_vaddr;    /* in:  4 KB aligned userspace address */
	uint32_t size_bytes;    /* in:  4 KB aligned byte length (max 96 MB) */
	uint32_t phys_list_ptr; /* in:  userspace pointer to uint32_t[size_bytes / 4096] */
	uint32_t n_pages;       /* out: number of pinned 4 KB pages */
};

#define JZ_AUX_IOC_MAGIC       'A'
#define JZ_AUX_IOC_INFO        _IOR(JZ_AUX_IOC_MAGIC,  0x01, struct jz_aux_info)
#define JZ_AUX_IOC_LOAD        _IOW(JZ_AUX_IOC_MAGIC,  0x02, struct jz_aux_load_req)
#define JZ_AUX_IOC_START       _IO(JZ_AUX_IOC_MAGIC,   0x03)
#define JZ_AUX_IOC_STOP        _IO(JZ_AUX_IOC_MAGIC,   0x04)
#define JZ_AUX_IOC_STATUS      _IOR(JZ_AUX_IOC_MAGIC,  0x05, struct jz_aux_status)
#define JZ_AUX_IOC_DMA_ALLOC   _IOWR(JZ_AUX_IOC_MAGIC, 0x06, struct jz_aux_dma_alloc)
#define JZ_AUX_IOC_DMA_FREE    _IOW(JZ_AUX_IOC_MAGIC,  0x07, uint32_t)
#define JZ_AUX_IOC_DMA_SYNC    _IOW(JZ_AUX_IOC_MAGIC,  0x08, struct jz_aux_dma_sync)
#define JZ_AUX_IOC_PIN_PAGES   _IOWR(JZ_AUX_IOC_MAGIC, 0x09, struct jz_aux_pin_pages)
#define JZ_AUX_IOC_UNPIN_PAGES _IO(JZ_AUX_IOC_MAGIC,   0x0A)

#endif /* _JZ_AUX_UAPI_H_ */
