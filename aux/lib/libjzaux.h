#ifndef _LIBJZAUX_H_
#define _LIBJZAUX_H_

#include <stdint.h>
#include <stddef.h>
#include "jz_aux_uapi.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct jz_aux_ctx {
	int fd;
	struct jz_aux_info info;
	volatile void *tcsm0;
	volatile void *tcsm1;
	volatile void *sram;
	size_t sram_mapped_size;
} jz_aux_ctx_t;

typedef struct jz_aux_dma_buf {
	void    *virt;       /* Userspace mapping (cached unless JZ_AUX_DMA_UNCACHED) */
	uint32_t phys;       /* Physical DDR2 address for AUX DMAGP1 */
	uint32_t size;       /* Actual allocated size in bytes */
	uint32_t slot;       /* Kernel DMA slot index */
	uint32_t flags;      /* JZ_AUX_DMA_CACHED / JZ_AUX_DMA_UNCACHED */
} jz_aux_dma_buf_t;

/* Open /dev/jz_aux, power on AUX/TCSM/VPUTLB/DMAGP1, and mmap TCSM0 (16KB) + SRAM (12KB). */
jz_aux_ctx_t *jz_aux_open(void);

/* Stop AUX, unmap TCSM/SRAM, and close /dev/jz_aux (powers AUX back OFF = 0 mW). */
void jz_aux_close(jz_aux_ctx_t *ctx);

/* Load flat bare-metal MIPS32 firmware binary at 0xF4000000 (TCSM1). */
int jz_aux_load(jz_aux_ctx_t *ctx, const void *fw_data, size_t fw_size,
                int clear_tcsm0, int auto_start);

/* Load firmware binary directly from a file on disk. */
int jz_aux_load_file(jz_aux_ctx_t *ctx, const char *path,
                     int clear_tcsm0, int auto_start);

int jz_aux_start(jz_aux_ctx_t *ctx);
int jz_aux_stop(jz_aux_ctx_t *ctx);
int jz_aux_status(jz_aux_ctx_t *ctx, struct jz_aux_status *st);

/* Map the 32 KB TCSM1 region (0x132C0000 / AUX 0xF4000000) uncached into userspace. */
volatile void *jz_aux_map_tcsm1(jz_aux_ctx_t *ctx);

/* Allocate and mmap a physically contiguous DDR2 buffer reachable by AUX DMAGP1 (up to 4 MB). */
int jz_aux_dma_alloc(jz_aux_ctx_t *ctx, size_t size, uint32_t flags, jz_aux_dma_buf_t *out);

/* Unmap and free a DDR2 DMA buffer. */
void jz_aux_dma_free(jz_aux_ctx_t *ctx, jz_aux_dma_buf_t *buf);

/* Flush/invalidate Main CPU L1 D-cache for a cached DDR2 DMA buffer range (size=0 => whole buf). */
int jz_aux_dma_sync(jz_aux_ctx_t *ctx, const jz_aux_dma_buf_t *buf,
                    uint32_t offset, uint32_t size, uint32_t dir);

/* Pin a 4 KB aligned read-only userspace buffer (<= 96 MB) for zero-copy AUX DMAGP1 access.
 * Writes physical DDR2 addresses into phys_list[size / 4096]. Returns pinned page count or <0. */
int jz_aux_pin_pages(jz_aux_ctx_t *ctx, const void *user_ptr, size_t size_bytes,
                     uint32_t *phys_list);
void jz_aux_unpin_pages(jz_aux_ctx_t *ctx);

#ifdef __cplusplus
}
#endif

#endif /* _LIBJZAUX_H_ */
