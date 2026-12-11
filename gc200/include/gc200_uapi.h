#ifndef RETROFW_GC200_UAPI_H
#define RETROFW_GC200_UAPI_H

#ifdef __KERNEL__
#include <linux/types.h>
#include <linux/ioctl.h>
#else
#include <stdint.h>
#include <sys/ioctl.h>
#endif

#define GC200_DEV_PATH "/dev/gc200"
#define GC200_IOC_MAGIC 'G'

#define GC200_MAX_CMD_WORDS  7680U /* ~30 KB user commands + headroom for kernel epilogue */

struct gc200_info {
	uint32_t model;
	uint32_t revision;
	uint32_t features;
	uint32_t minor_features0;
	uint32_t clock_mhz;
	uint32_t reserved;
};

struct gc200_alloc_req {
	uint32_t size;       /* in: requested bytes (rounded up to PAGE_SIZE) */
	uint32_t flags;      /* in: 0 = cached mmap (fast CPU, use SYNC), 1 = uncached */
	uint32_t handle;     /* out: buffer handle */
	uint32_t phys_addr;  /* out: physical DMA address (also mmap offset!) */
	uint32_t alloc_size; /* out: actual allocated page-aligned size */
};

struct gc200_free_req {
	uint32_t handle;
};

#define GC200_SYNC_TO_DEVICE   1U /* CPU wrote -> flush D-cache to RAM for GPU */
#define GC200_SYNC_FROM_DEVICE 2U /* GPU wrote -> invalidate D-cache for CPU */
#define GC200_SYNC_BOTH        3U /* Flush + invalidate */

struct gc200_sync_req {
	uint32_t handle;
	uint32_t offset;
	uint32_t size;       /* 0 = entire buffer */
	uint32_t direction;
};

struct gc200_submit_req {
	uint32_t cmd_ptr;    /* userspace pointer cast to uint32_t (MIPS32) */
	uint32_t num_words;  /* number of 32-bit Vivante FE command words */
	uint32_t timeout_ms; /* 0 = default 500ms */
	uint32_t flags;      /* reserved (0) */
};

#define GC200_IOC_INFO   _IOR(GC200_IOC_MAGIC, 0x01, struct gc200_info)
#define GC200_IOC_ALLOC  _IOWR(GC200_IOC_MAGIC, 0x02, struct gc200_alloc_req)
#define GC200_IOC_FREE   _IOW(GC200_IOC_MAGIC, 0x03, struct gc200_free_req)
#define GC200_IOC_SYNC   _IOW(GC200_IOC_MAGIC, 0x04, struct gc200_sync_req)
#define GC200_IOC_SUBMIT _IOW(GC200_IOC_MAGIC, 0x05, struct gc200_submit_req)

#endif /* RETROFW_GC200_UAPI_H */
