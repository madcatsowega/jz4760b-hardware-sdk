#ifndef RETROFW_LIBGC200_H
#define RETROFW_LIBGC200_H

#include <stdint.h>
#include <stddef.h>
#include "gc200_uapi.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
	GC200_FMT_RGB565   = 0, /* 16-bit RGB565 */
	GC200_FMT_ARGB8888 = 1, /* 32-bit 0xAARRGGBB (LE bytes: B,G,R,A) */
	GC200_FMT_XRGB8888 = 2, /* 32-bit 0xXXRRGGBB (LE bytes: B,G,R,X) */
	GC200_FMT_ABGR8888 = 3, /* 32-bit 0xAABBGGRR (LE bytes: R,G,B,A) */
	GC200_FMT_XBGR8888 = 4  /* 32-bit 0xXXBBGGRR (LE bytes: R,G,B,X) */
} gc200_format_t;

typedef enum {
	GC200_BLEND_NONE  = 0, /* Opaque copy / fill */
	GC200_BLEND_ALPHA = 1, /* Straight-alpha SrcOver: src*a + dst*(1-a) */
	GC200_BLEND_ADD   = 2, /* Additive: src*a + dst */
	GC200_BLEND_MOD   = 3  /* Color modulate: src * dst */
} gc200_blend_t;

typedef struct {
	uint32_t handle;
	uint32_t phys_addr;
	uint32_t alloc_size;
	uint32_t flags;
	void    *virt;
	int      width;
	int      height;
	int      stride;
	gc200_format_t format;
} gc200_surface_t;

typedef struct gc200_ctx gc200_ctx_t;

/* Lifecycle */
gc200_ctx_t *gc200_open(void);
void         gc200_close(gc200_ctx_t *ctx);
int          gc200_get_info(gc200_ctx_t *ctx, struct gc200_info *info);

/* Physically contiguous DMA surfaces */
int  gc200_alloc_surface(gc200_ctx_t *ctx, int width, int height,
                         gc200_format_t fmt, uint32_t flags,
                         gc200_surface_t *out);
void gc200_free_surface(gc200_ctx_t *ctx, gc200_surface_t *surf);
int  gc200_sync_surface(gc200_ctx_t *ctx, const gc200_surface_t *surf, uint32_t direction);

/* Wrap an external physical buffer (e.g., /dev/fb0 back-buffer page via FBIOGET_FSCREENINFO) */
void gc200_wrap_external(uint32_t phys_addr, void *virt, int width, int height,
                         int stride, gc200_format_t fmt, gc200_surface_t *out);

/* Batched command stream */
void gc200_begin(gc200_ctx_t *ctx);
int  gc200_flush(gc200_ctx_t *ctx);

void gc200_set_dest(gc200_ctx_t *ctx, const gc200_surface_t *dst);
void gc200_set_clip(gc200_ctx_t *ctx, int x, int y, int w, int h);

/* Hardware solid fill (argb32 = 0xAARRGGBB) */
void gc200_fill_rect(gc200_ctx_t *ctx, int x, int y, int w, int h,
                     uint32_t argb32, gc200_blend_t blend);

/* Hardware 1:1 BitBLT (supports cross-format e.g. ABGR8888 -> RGB565, alpha, opacity, color mod) */
void gc200_blit(gc200_ctx_t *ctx, const gc200_surface_t *src,
                int sx, int sy, int dx, int dy, int w, int h,
                gc200_blend_t blend, uint8_t opacity, uint32_t rgb_mod);

/* Hardware Stretch BitBLT */
void gc200_stretch_blit(gc200_ctx_t *ctx, const gc200_surface_t *src,
                        int sx, int sy, int sw, int sh,
                        int dx, int dy, int dw, int dh,
                        gc200_blend_t blend, uint8_t opacity, uint32_t rgb_mod);

/* 9-tap hardware filter kernel presets (Vivante PE 2.0 VR FilterBlt) */
typedef enum {
	GC200_KERNEL_GAUSSIAN_SOFT = 0, /* sigma=1.15 — silky lightmap upscale */
	GC200_KERNEL_GAUSSIAN_WIDE = 1, /* sigma=2.10 — dreamy bloom & frosted glass */
	GC200_KERNEL_LANCZOS3      = 2, /* crisp non-integer zoom */
	GC200_KERNEL_STREAK_H      = 3  /* wide horizontal anamorphic glow streak */
} gc200_kernel_t;

/* Flush PE2D cache + FE/PE stall within a batch (required when reading back
 * a surface previously rendered to in the same gc200_begin..gc200_flush batch) */
void gc200_barrier(gc200_ctx_t *ctx);

/* Enable/disable 4x4 Bayer ordered dithering on RGB565 destination writes */
void gc200_set_dither(gc200_ctx_t *ctx, int enabled);

/* Load 9-tap filter kernel coefficients (17 subpixel phases x 9 taps, Q2.14) */
void gc200_load_filter_kernel(gc200_ctx_t *ctx, gc200_kernel_t kernel, int is_vert);

/* Single-pass Horizontal (is_vert=0) or Vertical (is_vert=1) 9-tap Filter BitBLT */
void gc200_filter_blit(gc200_ctx_t *ctx, const gc200_surface_t *src,
                       int sx, int sy, int sw, int sh,
                       int dx, int dy, int dw, int dh,
                       int is_vert, gc200_blend_t blend, uint8_t opacity);

/* 2-pass separable H -> V 9-tap blur & upscale via an intermediate scratch surface
 * (tmp_h must be at least dw wide and sh tall; dst becomes active dest on exit). */
void gc200_blur_upscale(gc200_ctx_t *ctx,
                        const gc200_surface_t *src,
                        const gc200_surface_t *tmp_h,
                        const gc200_surface_t *dst,
                        int sx, int sy, int sw, int sh,
                        int dx, int dy, int dw, int dh,
                        gc200_kernel_t kernel,
                        gc200_blend_t final_blend, uint8_t opacity);

/* Bytes per pixel helper */
int gc200_format_bpp(gc200_format_t fmt);

#ifdef __cplusplus
}
#endif

#endif /* RETROFW_LIBGC200_H */
