#include "libgc200.h"
#include "../include/state_2d.xml.h"
#include "../include/cmdstream.xml.h"
#include "../include/state.xml.h"

#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>

#define GC200_BATCH_CAP   7680U
#define GC200_FLUSH_WATER 7200U

#define GC200_FILTER_TAPS     9
#define GC200_FILTER_PHASES   17
#define GC200_FILTER_COEFFS   (GC200_FILTER_PHASES * GC200_FILTER_TAPS) /* 153 */
#define GC200_FILTER_WORDS    ((GC200_FILTER_COEFFS + 1) / 2)          /* 77 */

struct gc200_ctx {
	int fd;
	struct gc200_info info;

	uint32_t *cmd;
	uint32_t  cmd_len;

	gc200_surface_t cur_dst;
	int has_dst;
	int clip_x, clip_y, clip_w, clip_h;

	/* Simple state cache within a batch */
	uint32_t last_dst_phys;
	uint32_t last_dst_stride;
	uint32_t last_dst_cfg;
	uint32_t last_src_phys;
	uint32_t last_src_stride;
	uint32_t last_src_cfg;
	uint32_t last_rgb_mod;
	gc200_blend_t last_blend;
	uint8_t  last_opacity;
	int      state_valid;
	int      dst_cfg_valid;
	int      rop_valid;
	int      blend_valid;
	int      dither_enabled;
	int      last_kernel_h;
	int      last_kernel_v;
	int      last_kernel_unified;
	int      kernels_built;
	uint32_t kernel_words[4][GC200_FILTER_WORDS];
};

static inline uint32_t load_state_hdr(uint32_t reg, uint32_t count)
{
	return VIV_FE_LOAD_STATE_HEADER_OP_LOAD_STATE
	     | VIV_FE_LOAD_STATE_HEADER_COUNT(count)
	     | VIV_FE_LOAD_STATE_HEADER_OFFSET(reg >> 2);
}

static inline void emit1(gc200_ctx_t *ctx, uint32_t reg, uint32_t val)
{
	ctx->cmd[ctx->cmd_len++] = load_state_hdr(reg, 1);
	ctx->cmd[ctx->cmd_len++] = val;
}

static inline void emit_pad(gc200_ctx_t *ctx)
{
	if (ctx->cmd_len & 1U)
		ctx->cmd[ctx->cmd_len++] = VIV_FE_NOP_HEADER_OP_NOP;
}

int gc200_format_bpp(gc200_format_t fmt)
{
	return (fmt == GC200_FMT_RGB565) ? 2 : 4;
}

static void format_to_hw(gc200_format_t fmt, uint32_t *hw_fmt, uint32_t *hw_swiz)
{
	switch (fmt) {
	case GC200_FMT_RGB565:
		*hw_fmt  = DE_FORMAT_R5G6B5;
		*hw_swiz = DE_SWIZZLE_ARGB;
		break;
	case GC200_FMT_XRGB8888:
		*hw_fmt  = DE_FORMAT_X8R8G8B8;
		*hw_swiz = DE_SWIZZLE_ARGB;
		break;
	case GC200_FMT_ABGR8888:
		*hw_fmt  = DE_FORMAT_A8R8G8B8;
		*hw_swiz = DE_SWIZZLE_ABGR;
		break;
	case GC200_FMT_XBGR8888:
		*hw_fmt  = DE_FORMAT_X8R8G8B8;
		*hw_swiz = DE_SWIZZLE_ABGR;
		break;
	case GC200_FMT_ARGB8888:
	default:
		*hw_fmt  = DE_FORMAT_A8R8G8B8;
		*hw_swiz = DE_SWIZZLE_ARGB;
		break;
	}
}

gc200_ctx_t *gc200_open(void)
{
	int fd = open(GC200_DEV_PATH, O_RDWR);
	if (fd < 0)
		return NULL;

	gc200_ctx_t *ctx = (gc200_ctx_t *)calloc(1, sizeof(*ctx));
	if (!ctx) {
		close(fd);
		return NULL;
	}

	ctx->fd = fd;
	ctx->cmd = (uint32_t *)malloc(GC200_BATCH_CAP * sizeof(uint32_t));
	if (!ctx->cmd) {
		close(fd);
		free(ctx);
		return NULL;
	}

	if (ioctl(fd, GC200_IOC_INFO, &ctx->info) < 0) {
		free(ctx->cmd);
		close(fd);
		free(ctx);
		return NULL;
	}

	return ctx;
}

void gc200_close(gc200_ctx_t *ctx)
{
	if (!ctx) return;
	if (ctx->cmd_len > 0)
		gc200_flush(ctx);
	free(ctx->cmd);
	if (ctx->fd >= 0)
		close(ctx->fd);
	free(ctx);
}

int gc200_get_info(gc200_ctx_t *ctx, struct gc200_info *info)
{
	if (!ctx || !info) return -1;
	*info = ctx->info;
	return 0;
}

int gc200_alloc_surface(gc200_ctx_t *ctx, int width, int height,
                        gc200_format_t fmt, uint32_t flags,
                        gc200_surface_t *out)
{
	if (!ctx || !out || width <= 0 || height <= 0)
		return -1;

	int bpp = gc200_format_bpp(fmt);
	/* Vivante 2D stride must be 16-byte aligned (64-byte is optimal for AXI bursts) */
	int stride = ((width * bpp) + 63) & ~63;
	uint32_t bytes = (uint32_t)stride * (uint32_t)height;

	struct gc200_alloc_req req;
	memset(&req, 0, sizeof(req));
	req.size  = bytes;
	req.flags = flags;

	if (ioctl(ctx->fd, GC200_IOC_ALLOC, &req) < 0)
		return -1;

	void *virt = mmap(NULL, req.alloc_size, PROT_READ | PROT_WRITE,
	                  MAP_SHARED, ctx->fd, (off_t)(req.phys_addr & 0x7FFFFFFFU));
	if (virt == MAP_FAILED) {
		struct gc200_free_req freq = { req.handle };
		ioctl(ctx->fd, GC200_IOC_FREE, &freq);
		return -1;
	}

	out->handle     = req.handle;
	out->phys_addr  = req.phys_addr;
	out->alloc_size = req.alloc_size;
	out->flags      = flags;
	out->virt       = virt;
	out->width      = width;
	out->height     = height;
	out->stride     = stride;
	out->format     = fmt;
	return 0;
}

void gc200_free_surface(gc200_ctx_t *ctx, gc200_surface_t *surf)
{
	if (!ctx || !surf) return;
	if (surf->virt && surf->alloc_size > 0)
		munmap(surf->virt, surf->alloc_size);
	if (surf->handle) {
		struct gc200_free_req freq = { surf->handle };
		ioctl(ctx->fd, GC200_IOC_FREE, &freq);
	}
	memset(surf, 0, sizeof(*surf));
}

int gc200_sync_surface(gc200_ctx_t *ctx, const gc200_surface_t *surf, uint32_t direction)
{
	if (!ctx || !surf || !surf->handle) return 0;
	if (surf->flags & 1U) return 0; /* uncached needs no D-cache sync */

	struct gc200_sync_req req;
	req.handle    = surf->handle;
	req.offset    = 0;
	req.size      = surf->alloc_size;
	req.direction = direction;
	return ioctl(ctx->fd, GC200_IOC_SYNC, &req);
}

void gc200_wrap_external(uint32_t phys_addr, void *virt, int width, int height,
                         int stride, gc200_format_t fmt, gc200_surface_t *out)
{
	memset(out, 0, sizeof(*out));
	out->phys_addr = phys_addr;
	out->virt      = virt;
	out->width     = width;
	out->height    = height;
	out->stride    = stride;
	out->format    = fmt;
}

void gc200_begin(gc200_ctx_t *ctx)
{
	if (!ctx) return;
	ctx->cmd_len = 0;
	ctx->state_valid = 0;
	ctx->dst_cfg_valid = 0;
	ctx->rop_valid = 0;
	ctx->blend_valid = 0;
	ctx->last_dst_phys = 0;
	ctx->last_src_phys = 0;
	ctx->last_kernel_h = -1;
	ctx->last_kernel_v = -1;
	ctx->last_kernel_unified = -1;

	/* Initialize neutral PE 2.0 state once per batch */
	emit1(ctx, VIVS_DE_ROT_ANGLE, 0);
	emit1(ctx, VIVS_DE_PE_TRANSPARENCY, 0);
	emit1(ctx, VIVS_DE_PE_CONFIG,
	      VIVS_DE_PE_CONFIG_DESTINATION_FETCH_DEFAULT |
	      VIVS_DE_PE_CONFIG_DESTINATION_FETCH_MASK);
	emit1(ctx, VIVS_DE_CLEAR_BYTE_MASK, 0xFFU);
	if (ctx->dither_enabled) {
		emit1(ctx, VIVS_DE_PE_DITHER_LOW,  0x6E4CA280U);
		emit1(ctx, VIVS_DE_PE_DITHER_HIGH, 0x5D7F91B3U);
	} else {
		emit1(ctx, VIVS_DE_PE_DITHER_LOW,  0x00000000U);
		emit1(ctx, VIVS_DE_PE_DITHER_HIGH, 0x00000000U);
	}
}

int gc200_flush(gc200_ctx_t *ctx)
{
	if (!ctx || ctx->cmd_len == 0)
		return 0;

	emit_pad(ctx);

	struct gc200_submit_req req;
	memset(&req, 0, sizeof(req));
	req.cmd_ptr    = (uint32_t)(uintptr_t)ctx->cmd;
	req.num_words  = ctx->cmd_len;
	req.timeout_ms = 500;

	int rc = ioctl(ctx->fd, GC200_IOC_SUBMIT, &req);
	ctx->cmd_len = 0;
	ctx->state_valid = 0;
	ctx->dst_cfg_valid = 0;
	ctx->rop_valid = 0;
	ctx->blend_valid = 0;
	return rc;
}

static void check_flush_room(gc200_ctx_t *ctx)
{
	if (ctx->cmd_len >= GC200_FLUSH_WATER) {
		gc200_surface_t saved_dst = ctx->cur_dst;
		int had_dst = ctx->has_dst;
		int cx = ctx->clip_x, cy = ctx->clip_y, cw = ctx->clip_w, ch = ctx->clip_h;
		gc200_flush(ctx);
		gc200_begin(ctx);
		if (had_dst) {
			gc200_set_dest(ctx, &saved_dst);
			gc200_set_clip(ctx, cx, cy, cw, ch);
		}
	}
}

void gc200_set_dest(gc200_ctx_t *ctx, const gc200_surface_t *dst)
{
	if (!ctx || !dst) return;
	check_flush_room(ctx);
	ctx->cur_dst = *dst;
	ctx->has_dst = 1;
	ctx->clip_x = 0;
	ctx->clip_y = 0;
	ctx->clip_w = dst->width;
	ctx->clip_h = dst->height;

	if (!ctx->state_valid || ctx->last_dst_phys != dst->phys_addr ||
	    ctx->last_dst_stride != (uint32_t)dst->stride) {
		emit1(ctx, VIVS_DE_DEST_ADDRESS, dst->phys_addr);
		emit1(ctx, VIVS_DE_DEST_STRIDE, VIVS_DE_DEST_STRIDE_STRIDE(dst->stride));
		emit1(ctx, VIVS_DE_DEST_ROTATION_CONFIG, 0);
		emit1(ctx, VIVS_DE_DEST_ROTATION_HEIGHT, 0);
		ctx->last_dst_phys   = dst->phys_addr;
		ctx->last_dst_stride = (uint32_t)dst->stride;
	}
	emit1(ctx, VIVS_DE_CLIP_TOP_LEFT,
	      VIVS_DE_CLIP_TOP_LEFT_X(0) | VIVS_DE_CLIP_TOP_LEFT_Y(0));
	emit1(ctx, VIVS_DE_CLIP_BOTTOM_RIGHT,
	      VIVS_DE_CLIP_BOTTOM_RIGHT_X(dst->width) |
	      VIVS_DE_CLIP_BOTTOM_RIGHT_Y(dst->height));
	ctx->state_valid = 1;
}

void gc200_set_clip(gc200_ctx_t *ctx, int x, int y, int w, int h)
{
	if (!ctx || !ctx->has_dst) return;
	check_flush_room(ctx);
	if (x < 0) { w += x; x = 0; }
	if (y < 0) { h += y; y = 0; }
	if (x + w > ctx->cur_dst.width)  w = ctx->cur_dst.width - x;
	if (y + h > ctx->cur_dst.height) h = ctx->cur_dst.height - y;
	if (w < 0) w = 0;
	if (h < 0) h = 0;

	ctx->clip_x = x;
	ctx->clip_y = y;
	ctx->clip_w = w;
	ctx->clip_h = h;

	emit1(ctx, VIVS_DE_CLIP_TOP_LEFT,
	      VIVS_DE_CLIP_TOP_LEFT_X(x) | VIVS_DE_CLIP_TOP_LEFT_Y(y));
	emit1(ctx, VIVS_DE_CLIP_BOTTOM_RIGHT,
	      VIVS_DE_CLIP_BOTTOM_RIGHT_X(x + w) | VIVS_DE_CLIP_BOTTOM_RIGHT_Y(y + h));
}

static void emit_blend_state(gc200_ctx_t *ctx, gc200_blend_t blend,
                             uint8_t opacity, uint32_t rgb_mod, int is_solid_fill)
{
	uint32_t clean_mod = rgb_mod & 0x00FFFFFFU;
	if (ctx->blend_valid && ctx->last_blend == blend &&
	    ctx->last_opacity == opacity && ctx->last_rgb_mod == clean_mod) {
		return;
	}
	ctx->blend_valid  = 1;
	ctx->last_blend   = blend;
	ctx->last_opacity = opacity;
	ctx->last_rgb_mod = clean_mod;

	int has_rgb_mod = (clean_mod != 0x00FFFFFFU);

	if (blend == GC200_BLEND_NONE && opacity == 255 && !has_rgb_mod) {
		emit1(ctx, VIVS_DE_ALPHA_CONTROL, VIVS_DE_ALPHA_CONTROL_ENABLE_OFF);
		emit1(ctx, VIVS_DE_ALPHA_MODES, 0);
		emit1(ctx, VIVS_DE_COLOR_MULTIPLY_MODES, 0);
		return;
	}

	uint32_t global_src = ((uint32_t)opacity << 24) | (rgb_mod & 0x00FFFFFFU);
	emit1(ctx, VIVS_DE_GLOBAL_SRC_COLOR, global_src);
	emit1(ctx, VIVS_DE_GLOBAL_DEST_COLOR, 0xFFFFFFFFU);
	emit1(ctx, VIVS_DE_ALPHA_CONTROL, VIVS_DE_ALPHA_CONTROL_ENABLE_ON);

	uint32_t src_global_alpha = (opacity < 255)
		? VIVS_DE_ALPHA_MODES_GLOBAL_SRC_ALPHA_MODE_SCALED
		: VIVS_DE_ALPHA_MODES_GLOBAL_SRC_ALPHA_MODE_NORMAL;

	uint32_t mult = 0;
	if (has_rgb_mod) {
		if (opacity < 255) {
			/* Fold global opacity into RGB mod so single GLOBAL_PREMULTIPLY_COLOR handles both */
			uint32_t r = (((rgb_mod >> 16) & 0xFFU) * opacity + 127U) / 255U;
			uint32_t g = (((rgb_mod >>  8) & 0xFFU) * opacity + 127U) / 255U;
			uint32_t b = (((rgb_mod      ) & 0xFFU) * opacity + 127U) / 255U;
			global_src = ((uint32_t)opacity << 24) | (r << 16) | (g << 8) | b;
			/* Re-emit updated GLOBAL_SRC_COLOR */
			ctx->cmd[ctx->cmd_len - 5] = global_src;
		}
		mult |= VIVS_DE_COLOR_MULTIPLY_MODES_SRC_GLOBAL_PREMULTIPLY_COLOR;
	} else if (opacity < 255) {
		mult |= VIVS_DE_COLOR_MULTIPLY_MODES_SRC_GLOBAL_PREMULTIPLY_ALPHA;
	}

	uint32_t modes = VIVS_DE_ALPHA_MODES_SRC_ALPHA_MODE_NORMAL
	               | VIVS_DE_ALPHA_MODES_DST_ALPHA_MODE_NORMAL
	               | src_global_alpha
	               | VIVS_DE_ALPHA_MODES_GLOBAL_DST_ALPHA_MODE_NORMAL;

	if (blend == GC200_BLEND_NONE) {
		/* Opaque copy/fill with global opacity or RGB color mod */
		if (opacity < 255) {
			mult |= VIVS_DE_COLOR_MULTIPLY_MODES_SRC_PREMULTIPLY_ENABLE;
			modes |= VIVS_DE_ALPHA_MODES_SRC_BLENDING_MODE(DE_BLENDMODE_ONE)
			      |  VIVS_DE_ALPHA_MODES_DST_BLENDING_MODE(DE_BLENDMODE_INVERSED);
		} else {
			modes |= VIVS_DE_ALPHA_MODES_SRC_BLENDING_MODE(DE_BLENDMODE_ONE)
			      |  VIVS_DE_ALPHA_MODES_DST_BLENDING_MODE(DE_BLENDMODE_ZERO);
		}
	} else if (blend == GC200_BLEND_ALPHA) {
		/* Straight-alpha SrcOver: src*sa + dst*(1-sa) */
		(void)is_solid_fill;
		mult |= VIVS_DE_COLOR_MULTIPLY_MODES_SRC_PREMULTIPLY_ENABLE;
		modes |= VIVS_DE_ALPHA_MODES_SRC_BLENDING_MODE(DE_BLENDMODE_ONE)
		      |  VIVS_DE_ALPHA_MODES_DST_BLENDING_MODE(DE_BLENDMODE_INVERSED);
	} else if (blend == GC200_BLEND_ADD) {
		/* Additive: src*sa + dst*1 */
		mult |= VIVS_DE_COLOR_MULTIPLY_MODES_SRC_PREMULTIPLY_ENABLE;
		modes |= VIVS_DE_ALPHA_MODES_SRC_BLENDING_MODE(DE_BLENDMODE_ONE)
		      |  VIVS_DE_ALPHA_MODES_DST_BLENDING_MODE(DE_BLENDMODE_ONE);
	} else if (blend == GC200_BLEND_MOD) {
		/* Color modulate: src*dst */
		modes |= VIVS_DE_ALPHA_MODES_SRC_BLENDING_MODE(DE_BLENDMODE_ZERO)
		      |  VIVS_DE_ALPHA_MODES_DST_BLENDING_MODE(DE_BLENDMODE_COLOR);
	}

	emit1(ctx, VIVS_DE_COLOR_MULTIPLY_MODES, mult);
	emit1(ctx, VIVS_DE_ALPHA_MODES, modes);
}

static void emit_draw_rect(gc200_ctx_t *ctx, int x, int y, int w, int h)
{
	emit_pad(ctx);
	ctx->cmd[ctx->cmd_len++] = VIV_FE_DRAW_2D_HEADER_OP_DRAW_2D
	                         | VIV_FE_DRAW_2D_HEADER_COUNT(1);
	ctx->cmd[ctx->cmd_len++] = 0x00000000U;
	ctx->cmd[ctx->cmd_len++] = VIV_FE_DRAW_2D_TOP_LEFT_X(x)
	                         | VIV_FE_DRAW_2D_TOP_LEFT_Y(y);
	ctx->cmd[ctx->cmd_len++] = VIV_FE_DRAW_2D_BOTTOM_RIGHT_X(x + w)
	                         | VIV_FE_DRAW_2D_BOTTOM_RIGHT_Y(y + h);
}

void gc200_fill_rect(gc200_ctx_t *ctx, int x, int y, int w, int h,
                     uint32_t argb32, gc200_blend_t blend)
{
	if (!ctx || !ctx->has_dst || w <= 0 || h <= 0) return;

	/* Clamp against clip rect to guarantee non-negative unsigned HW coords */
	int x0 = x < ctx->clip_x ? ctx->clip_x : x;
	int y0 = y < ctx->clip_y ? ctx->clip_y : y;
	int x1 = (x + w) > (ctx->clip_x + ctx->clip_w) ? (ctx->clip_x + ctx->clip_w) : (x + w);
	int y1 = (y + h) > (ctx->clip_y + ctx->clip_h) ? (ctx->clip_y + ctx->clip_h) : (y + h);
	if (x1 <= x0 || y1 <= y0) return;

	check_flush_room(ctx);

	uint32_t dst_fmt, dst_swiz;
	format_to_hw(ctx->cur_dst.format, &dst_fmt, &dst_swiz);

	uint32_t dst_cfg = VIVS_DE_DEST_CONFIG_FORMAT(dst_fmt)
	                 | VIVS_DE_DEST_CONFIG_SWIZZLE(dst_swiz)
	                 | VIVS_DE_DEST_CONFIG_COMMAND_CLEAR;
	if (!ctx->dst_cfg_valid || ctx->last_dst_cfg != dst_cfg) {
		emit1(ctx, VIVS_DE_DEST_CONFIG, dst_cfg);
		ctx->last_dst_cfg = dst_cfg;
		ctx->dst_cfg_valid = 1;
	}

	emit1(ctx, VIVS_DE_CLEAR_PIXEL_VALUE32, argb32);
	if (!ctx->rop_valid) {
		emit1(ctx, VIVS_DE_ROP,
		      VIVS_DE_ROP_ROP_FG(0xCCU) | VIVS_DE_ROP_ROP_BG(0xCCU) |
		      VIVS_DE_ROP_TYPE_ROP2_SOURCE);
		ctx->rop_valid = 1;
	}

	if (blend == GC200_BLEND_ALPHA && ((argb32 >> 24) < 255)) {
		/* For CLEAR with alpha, source color is CLEAR_PIXEL_VALUE32 */
		emit_blend_state(ctx, GC200_BLEND_ALPHA, 255, 0x00FFFFFFU, 1);
	} else {
		emit_blend_state(ctx, GC200_BLEND_NONE, 255, 0x00FFFFFFU, 1);
	}

	emit_draw_rect(ctx, x0, y0, x1 - x0, y1 - y0);
}

void gc200_blit(gc200_ctx_t *ctx, const gc200_surface_t *src,
                int sx, int sy, int dx, int dy, int w, int h,
                gc200_blend_t blend, uint8_t opacity, uint32_t rgb_mod)
{
	if (!ctx || !ctx->has_dst || !src || w <= 0 || h <= 0 || opacity == 0)
		return;

	/* Clip source and destination against bounds & clip rect */
	if (sx < 0) { dx -= sx; w += sx; sx = 0; }
	if (sy < 0) { dy -= sy; h += sy; sy = 0; }
	if (dx < ctx->clip_x) { int d = ctx->clip_x - dx; sx += d; dx += d; w -= d; }
	if (dy < ctx->clip_y) { int d = ctx->clip_y - dy; sy += d; dy += d; h -= d; }
	if (sx + w > src->width)  w = src->width - sx;
	if (sy + h > src->height) h = src->height - sy;
	if (dx + w > ctx->clip_x + ctx->clip_w) w = (ctx->clip_x + ctx->clip_w) - dx;
	if (dy + h > ctx->clip_y + ctx->clip_h) h = (ctx->clip_y + ctx->clip_h) - dy;
	if (w <= 0 || h <= 0) return;

	check_flush_room(ctx);

	uint32_t src_fmt, src_swiz, dst_fmt, dst_swiz;
	format_to_hw(src->format, &src_fmt, &src_swiz);
	format_to_hw(ctx->cur_dst.format, &dst_fmt, &dst_swiz);

	uint32_t src_cfg = VIVS_DE_SRC_CONFIG_SOURCE_FORMAT(src_fmt)
	                 | VIVS_DE_SRC_CONFIG_SWIZZLE(src_swiz)
	                 | VIVS_DE_SRC_CONFIG_PE10_SOURCE_FORMAT(src_fmt)
	                 | VIVS_DE_SRC_CONFIG_LOCATION_MEMORY;

	if (!ctx->state_valid || ctx->last_src_phys != src->phys_addr ||
	    ctx->last_src_stride != (uint32_t)src->stride ||
	    ctx->last_src_cfg != src_cfg) {
		emit1(ctx, VIVS_DE_SRC_ADDRESS, src->phys_addr);
		emit1(ctx, VIVS_DE_SRC_STRIDE, VIVS_DE_SRC_STRIDE_STRIDE(src->stride));
		emit1(ctx, VIVS_DE_SRC_ROTATION_CONFIG, 0);
		emit1(ctx, VIVS_DE_SRC_ROTATION_HEIGHT, 0);
		emit1(ctx, VIVS_DE_SRC_CONFIG, src_cfg);
		ctx->last_src_phys   = src->phys_addr;
		ctx->last_src_stride = (uint32_t)src->stride;
		ctx->last_src_cfg    = src_cfg;
	}

	emit1(ctx, VIVS_DE_SRC_ORIGIN,
	      VIVS_DE_SRC_ORIGIN_X(sx) | VIVS_DE_SRC_ORIGIN_Y(sy));
	emit1(ctx, VIVS_DE_SRC_SIZE,
	      VIVS_DE_SRC_SIZE_X(w) | VIVS_DE_SRC_SIZE_Y(h));

	uint32_t dst_cfg = VIVS_DE_DEST_CONFIG_FORMAT(dst_fmt)
	                 | VIVS_DE_DEST_CONFIG_SWIZZLE(dst_swiz)
	                 | VIVS_DE_DEST_CONFIG_COMMAND_BIT_BLT;
	if (!ctx->dst_cfg_valid || ctx->last_dst_cfg != dst_cfg) {
		emit1(ctx, VIVS_DE_DEST_CONFIG, dst_cfg);
		ctx->last_dst_cfg = dst_cfg;
		ctx->dst_cfg_valid = 1;
	}

	if (!ctx->rop_valid) {
		emit1(ctx, VIVS_DE_ROP,
		      VIVS_DE_ROP_ROP_FG(0xCCU) | VIVS_DE_ROP_ROP_BG(0xCCU) |
		      VIVS_DE_ROP_TYPE_ROP2_SOURCE);
		ctx->rop_valid = 1;
	}

	emit_blend_state(ctx, blend, opacity, rgb_mod, 0);
	emit_draw_rect(ctx, dx, dy, w, h);
}

void gc200_stretch_blit(gc200_ctx_t *ctx, const gc200_surface_t *src,
                        int sx, int sy, int sw, int sh,
                        int dx, int dy, int dw, int dh,
                        gc200_blend_t blend, uint8_t opacity, uint32_t rgb_mod)
{
	if (!ctx || !ctx->has_dst || !src || sw <= 0 || sh <= 0 || dw <= 0 || dh <= 0 || opacity == 0)
		return;

	if (sw == dw && sh == dh) {
		gc200_blit(ctx, src, sx, sy, dx, dy, sw, sh, blend, opacity, rgb_mod);
		return;
	}

	/* Compute 16.16 source step factors from original unclipped rects */
	uint32_t factor_x = (dw > 1 && sw > 1) ? (uint32_t)(((uint64_t)(sw - 1) << 16) / (uint32_t)(dw - 1))
	                                       : (uint32_t)(((uint64_t)sw << 16) / (uint32_t)dw);
	uint32_t factor_y = (dh > 1 && sh > 1) ? (uint32_t)(((uint64_t)(sh - 1) << 16) / (uint32_t)(dh - 1))
	                                       : (uint32_t)(((uint64_t)sh << 16) / (uint32_t)dh);

	/* Clamp out-of-bounds source rect against src dimensions first */
	if (sx < 0) {
		int clip_s = -sx;
		if (clip_s >= sw) return;
		int shift_d = (int)(((int64_t)clip_s * dw) / sw);
		sx = 0; sw -= clip_s;
		dx += shift_d; dw -= shift_d;
	}
	if (sy < 0) {
		int clip_s = -sy;
		if (clip_s >= sh) return;
		int shift_d = (int)(((int64_t)clip_s * dh) / sh);
		sy = 0; sh -= clip_s;
		dy += shift_d; dh -= shift_d;
	}
	if (sx + sw > src->width) {
		int new_sw = src->width - sx;
		if (new_sw <= 0) return;
		dw = (int)(((int64_t)dw * new_sw) / sw);
		sw = new_sw;
	}
	if (sy + sh > src->height) {
		int new_sh = src->height - sy;
		if (new_sh <= 0) return;
		dh = (int)(((int64_t)dh * new_sh) / sh);
		sh = new_sh;
	}
	if (sw <= 0 || sh <= 0 || dw <= 0 || dh <= 0)
		return;

	/* Clip destination rect cleanly against active clip box in 16.16 fixed point */
	int clip_x1 = ctx->clip_x;
	int clip_y1 = ctx->clip_y;
	int clip_x2 = ctx->clip_x + ctx->clip_w;
	int clip_y2 = ctx->clip_y + ctx->clip_h;
	if (dx >= clip_x2 || dy >= clip_y2 || dx + dw <= clip_x1 || dy + dh <= clip_y1)
		return;

	uint32_t frac_x = 0, frac_y = 0;
	if (dx < clip_x1) {
		int skip = clip_x1 - dx;
		uint64_t adv = (uint64_t)skip * factor_x;
		int s_adv = (int)(adv >> 16);
		sx += s_adv;
		sw -= s_adv;
		frac_x = (uint32_t)(adv & 0xFFFFU);
		dw -= skip;
		dx = clip_x1;
	}
	if (dy < clip_y1) {
		int skip = clip_y1 - dy;
		uint64_t adv = (uint64_t)skip * factor_y;
		int s_adv = (int)(adv >> 16);
		sy += s_adv;
		sh -= s_adv;
		frac_y = (uint32_t)(adv & 0xFFFFU);
		dh -= skip;
		dy = clip_y1;
	}
	if (dx + dw > clip_x2)
		dw = clip_x2 - dx;
	if (dy + dh > clip_y2)
		dh = clip_y2 - dy;

	if (sx + sw > src->width)  sw = src->width - sx;
	if (sy + sh > src->height) sh = src->height - sy;
	if (dw <= 0 || dh <= 0 || sw <= 0 || sh <= 0 || sx >= src->width || sy >= src->height)
		return;

	check_flush_room(ctx);

	uint32_t src_fmt, src_swiz, dst_fmt, dst_swiz;
	format_to_hw(src->format, &src_fmt, &src_swiz);
	format_to_hw(ctx->cur_dst.format, &dst_fmt, &dst_swiz);

	uint32_t src_cfg = VIVS_DE_SRC_CONFIG_SOURCE_FORMAT(src_fmt)
	                 | VIVS_DE_SRC_CONFIG_SWIZZLE(src_swiz)
	                 | VIVS_DE_SRC_CONFIG_PE10_SOURCE_FORMAT(src_fmt)
	                 | VIVS_DE_SRC_CONFIG_LOCATION_MEMORY;

	if (!ctx->state_valid || ctx->last_src_phys != src->phys_addr ||
	    ctx->last_src_stride != (uint32_t)src->stride ||
	    ctx->last_src_cfg != src_cfg) {
		emit1(ctx, VIVS_DE_SRC_ADDRESS, src->phys_addr);
		emit1(ctx, VIVS_DE_SRC_STRIDE, VIVS_DE_SRC_STRIDE_STRIDE(src->stride));
		emit1(ctx, VIVS_DE_SRC_ROTATION_CONFIG, 0);
		emit1(ctx, VIVS_DE_SRC_ROTATION_HEIGHT, 0);
		emit1(ctx, VIVS_DE_SRC_CONFIG, src_cfg);
		ctx->last_src_phys   = src->phys_addr;
		ctx->last_src_stride = (uint32_t)src->stride;
		ctx->last_src_cfg    = src_cfg;
	}

	emit1(ctx, VIVS_DE_SRC_ORIGIN,
	      VIVS_DE_SRC_ORIGIN_X(sx) | VIVS_DE_SRC_ORIGIN_Y(sy));
	emit1(ctx, VIVS_DE_SRC_ORIGIN_FRACTION,
	      VIVS_DE_SRC_ORIGIN_FRACTION_X(frac_x) | VIVS_DE_SRC_ORIGIN_FRACTION_Y(frac_y));
	emit1(ctx, VIVS_DE_SRC_SIZE,
	      VIVS_DE_SRC_SIZE_X(sw) | VIVS_DE_SRC_SIZE_Y(sh));
	emit1(ctx, VIVS_DE_STRETCH_FACTOR_LOW, VIVS_DE_STRETCH_FACTOR_LOW_X(factor_x));
	emit1(ctx, VIVS_DE_STRETCH_FACTOR_HIGH, VIVS_DE_STRETCH_FACTOR_HIGH_Y(factor_y));

	uint32_t dst_cfg = VIVS_DE_DEST_CONFIG_FORMAT(dst_fmt)
	                 | VIVS_DE_DEST_CONFIG_SWIZZLE(dst_swiz)
	                 | VIVS_DE_DEST_CONFIG_COMMAND_STRETCH_BLT;
	if (!ctx->dst_cfg_valid || ctx->last_dst_cfg != dst_cfg) {
		emit1(ctx, VIVS_DE_DEST_CONFIG, dst_cfg);
		ctx->last_dst_cfg = dst_cfg;
		ctx->dst_cfg_valid = 1;
	}

	if (!ctx->rop_valid) {
		emit1(ctx, VIVS_DE_ROP,
		      VIVS_DE_ROP_ROP_FG(0xCCU) | VIVS_DE_ROP_ROP_BG(0xCCU) |
		      VIVS_DE_ROP_TYPE_ROP2_SOURCE);
		ctx->rop_valid = 1;
	}

	emit_blend_state(ctx, blend, opacity, rgb_mod, 0);
	emit_draw_rect(ctx, dx, dy, dw, dh);
}

void gc200_barrier(gc200_ctx_t *ctx)
{
	if (!ctx) return;
	check_flush_room(ctx);
	emit1(ctx, VIVS_GL_FLUSH_CACHE,
	      VIVS_GL_FLUSH_CACHE_COLOR | VIVS_GL_FLUSH_CACHE_PE2D);
	emit1(ctx, VIVS_GL_SEMAPHORE_TOKEN, 0x00000701U); /* FROM=FE(1), TO=PE(7) */
	emit_pad(ctx);
	ctx->cmd[ctx->cmd_len++] = VIV_FE_STALL_HEADER_OP_STALL;
	ctx->cmd[ctx->cmd_len++] = 0x00000701U;
}

void gc200_set_dither(gc200_ctx_t *ctx, int enabled)
{
	if (!ctx) return;
	ctx->dither_enabled = enabled ? 1 : 0;
	check_flush_room(ctx);
	if (ctx->dither_enabled) {
		/* Standard 4x4 Bayer ordered dither matrix (16 x 4-bit thresholds) */
		emit1(ctx, VIVS_DE_PE_DITHER_LOW,  0x6E4CA280U);
		emit1(ctx, VIVS_DE_PE_DITHER_HIGH, 0x5D7F91B3U);
	} else {
		emit1(ctx, VIVS_DE_PE_DITHER_LOW,  0x00000000U);
		emit1(ctx, VIVS_DE_PE_DITHER_HIGH, 0x00000000U);
	}
}

static double sinc_val(double x)
{
	if (fabs(x) < 1e-8) return 1.0;
	double px = 3.14159265358979323846 * x;
	return sin(px) / px;
}

static void build_filter_kernels(gc200_ctx_t *ctx)
{
	if (ctx->kernels_built) return;

	for (int k = 0; k < 4; k++) {
		int16_t coeffs[GC200_FILTER_COEFFS + 1];
		memset(coeffs, 0, sizeof(coeffs));

		double sigma = 1.15;
		if (k == GC200_KERNEL_GAUSSIAN_WIDE) sigma = 2.10;
		else if (k == GC200_KERNEL_STREAK_H) sigma = 3.20;

		for (int p = 0; p < GC200_FILTER_PHASES; p++) {
			/* Vivante VR uses 5-bit subpixel index mirrored around 16 (0..0.5) */
			double frac = (double)p / 32.0;
			double w[GC200_FILTER_TAPS];
			double sum = 0.0;

			for (int t = 0; t < GC200_FILTER_TAPS; t++) {
				double x = (double)(t - 4) - frac;
				double val;
				if (k == GC200_KERNEL_LANCZOS3) {
					val = (fabs(x) < 3.0) ? (sinc_val(x) * sinc_val(x / 3.0)) : 0.0;
				} else {
					val = exp(-0.5 * (x * x) / (sigma * sigma));
				}
				w[t] = val;
				sum += val;
			}
			if (sum < 1e-9) sum = 1.0;

			int qsum = 0;
			int16_t q[GC200_FILTER_TAPS];
			for (int t = 0; t < GC200_FILTER_TAPS; t++) {
				double scaled = (w[t] / sum) * 16384.0;
				int iv = (scaled >= 0.0) ? (int)(scaled + 0.5) : (int)(scaled - 0.5);
				if (iv > 32767) iv = 32767;
				if (iv < -32768) iv = -32768;
				q[t] = (int16_t)iv;
				qsum += iv;
			}
			/* Exact DC preservation: sum(taps) == 16384 (1.0 in Q2.14) */
			q[4] = (int16_t)(q[4] + (16384 - qsum));

			for (int t = 0; t < GC200_FILTER_TAPS; t++) {
				coeffs[p * GC200_FILTER_TAPS + t] = q[t];
			}
		}

		for (int i = 0; i < GC200_FILTER_WORDS; i++) {
			uint16_t lo = (uint16_t)coeffs[i * 2];
			uint16_t hi = (uint16_t)coeffs[i * 2 + 1];
			ctx->kernel_words[k][i] = (uint32_t)lo | ((uint32_t)hi << 16);
		}
	}

	ctx->kernels_built = 1;
}

void gc200_load_filter_kernel(gc200_ctx_t *ctx, gc200_kernel_t kernel, int is_vert)
{
	if (!ctx) return;
	int k = (int)kernel;
	if (k < 0 || k > 3) k = 0;
	build_filter_kernels(ctx);

	if (ctx->last_kernel_unified == k)
		return;

	/* Reserve room for header + 77 words + alignment */
	if (ctx->cmd_len + GC200_FILTER_WORDS + 8 >= GC200_BATCH_CAP) {
		gc200_surface_t saved_dst = ctx->cur_dst;
		int had_dst = ctx->has_dst;
		int cx = ctx->clip_x, cy = ctx->clip_y, cw = ctx->clip_w, ch = ctx->clip_h;
		gc200_flush(ctx);
		gc200_begin(ctx);
		if (had_dst) {
			gc200_set_dest(ctx, &saved_dst);
			gc200_set_clip(ctx, cx, cy, cw, ch);
		}
	}

	/* Load into unified VIVS_DE_FILTER_KERNEL(0) (0x1800) used by 2-pass HOR/VER FilterBlt */
	emit_pad(ctx);
	ctx->cmd[ctx->cmd_len++] = load_state_hdr(VIVS_DE_FILTER_KERNEL(0), GC200_FILTER_WORDS);
	memcpy(&ctx->cmd[ctx->cmd_len], ctx->kernel_words[k],
	       GC200_FILTER_WORDS * sizeof(uint32_t));
	ctx->cmd_len += GC200_FILTER_WORDS;
	emit_pad(ctx);

	ctx->last_kernel_unified = k;
	if (is_vert) ctx->last_kernel_v = k;
	else         ctx->last_kernel_h = k;
}

void gc200_filter_blit(gc200_ctx_t *ctx, const gc200_surface_t *src,
                       int sx, int sy, int sw, int sh,
                       int dx, int dy, int dw, int dh,
                       int is_vert, gc200_blend_t blend, uint8_t opacity)
{
	if (!ctx || !ctx->has_dst || !src || sw <= 0 || sh <= 0 || dw <= 0 || dh <= 0 || opacity == 0)
		return;

	if (sx < 0) { sw += sx; sx = 0; }
	if (sy < 0) { sh += sy; sy = 0; }
	if (sx + sw > src->width)  sw = src->width - sx;
	if (sy + sh > src->height) sh = src->height - sy;
	if (sw <= 0 || sh <= 0) return;

	if (dx < 0 || dy < 0 || dx + dw > ctx->cur_dst.width || dy + dh > ctx->cur_dst.height) {
		if (dx < 0) { dw += dx; dx = 0; }
		if (dy < 0) { dh += dy; dy = 0; }
		if (dx + dw > ctx->cur_dst.width)  dw = ctx->cur_dst.width - dx;
		if (dy + dh > ctx->cur_dst.height) dh = ctx->cur_dst.height - dy;
		if (dw <= 0 || dh <= 0) return;
	}

	check_flush_room(ctx);

	uint32_t factor_x = (dw > 1 && sw > 1)
		? (uint32_t)(((uint64_t)(sw - 1) << 16) / (uint32_t)(dw - 1))
		: 0x00010000U;
	uint32_t factor_y = (dh > 1 && sh > 1)
		? (uint32_t)(((uint64_t)(sh - 1) << 16) / (uint32_t)(dh - 1))
		: 0x00010000U;

	uint32_t src_fmt, src_swiz, dst_fmt, dst_swiz;
	format_to_hw(src->format, &src_fmt, &src_swiz);
	format_to_hw(ctx->cur_dst.format, &dst_fmt, &dst_swiz);

	uint32_t src_cfg = VIVS_DE_SRC_CONFIG_SOURCE_FORMAT(src_fmt)
	                 | VIVS_DE_SRC_CONFIG_SWIZZLE(src_swiz)
	                 | VIVS_DE_SRC_CONFIG_PE10_SOURCE_FORMAT(src_fmt)
	                 | VIVS_DE_SRC_CONFIG_SRC_RELATIVE_ABSOLUTE
	                 | VIVS_DE_SRC_CONFIG_LOCATION_MEMORY;

	emit1(ctx, VIVS_DE_SRC_ADDRESS, src->phys_addr);
	emit1(ctx, VIVS_DE_SRC_STRIDE, VIVS_DE_SRC_STRIDE_STRIDE(src->stride));
	emit1(ctx, VIVS_DE_SRC_ROTATION_CONFIG, 0);
	emit1(ctx, VIVS_DE_SRC_ROTATION_HEIGHT, 0);
	emit1(ctx, VIVS_DE_SRC_CONFIG, src_cfg);
	ctx->last_src_phys   = src->phys_addr;
	ctx->last_src_stride = (uint32_t)src->stride;
	ctx->last_src_cfg    = src_cfg;

	emit1(ctx, VIVS_DE_STRETCH_FACTOR_LOW,  VIVS_DE_STRETCH_FACTOR_LOW_X(factor_x));
	emit1(ctx, VIVS_DE_STRETCH_FACTOR_HIGH, VIVS_DE_STRETCH_FACTOR_HIGH_Y(factor_y));

	/* VR source clamping bounds and 16.16 origin */
	emit1(ctx, VIVS_DE_VR_SOURCE_IMAGE_LOW,
	      VIVS_DE_VR_SOURCE_IMAGE_LOW_LEFT(sx) |
	      VIVS_DE_VR_SOURCE_IMAGE_LOW_TOP(sy));
	emit1(ctx, VIVS_DE_VR_SOURCE_IMAGE_HIGH,
	      VIVS_DE_VR_SOURCE_IMAGE_HIGH_RIGHT(sx + sw) |
	      VIVS_DE_VR_SOURCE_IMAGE_HIGH_BOTTOM(sy + sh));

	uint32_t orig_x = ((uint32_t)sx << 16) + (factor_x >> 1);
	uint32_t orig_y = ((uint32_t)sy << 16) + (factor_y >> 1);
	emit1(ctx, VIVS_DE_VR_SOURCE_ORIGIN_LOW,  VIVS_DE_VR_SOURCE_ORIGIN_LOW_X(orig_x));
	emit1(ctx, VIVS_DE_VR_SOURCE_ORIGIN_HIGH, VIVS_DE_VR_SOURCE_ORIGIN_HIGH_Y(orig_y));

	emit1(ctx, VIVS_DE_VR_TARGET_WINDOW_LOW,
	      VIVS_DE_VR_TARGET_WINDOW_LOW_LEFT(dx) |
	      VIVS_DE_VR_TARGET_WINDOW_LOW_TOP(dy));
	emit1(ctx, VIVS_DE_VR_TARGET_WINDOW_HIGH,
	      VIVS_DE_VR_TARGET_WINDOW_HIGH_RIGHT(dx + dw) |
	      VIVS_DE_VR_TARGET_WINDOW_HIGH_BOTTOM(dy + dh));

	/* Note: Vivante masked-register *_MASK bits are active-HIGH write-disable masks (0 = write!) */
	emit1(ctx, VIVS_DE_VR_CONFIG_EX,
	      VIVS_DE_VR_CONFIG_EX_VERTICAL_LINE_WIDTH_AUTO |
	      VIVS_DE_VR_CONFIG_EX_FILTER_TAP(GC200_FILTER_TAPS));

	uint32_t cmd_bit = is_vert
		? VIVS_DE_DEST_CONFIG_COMMAND_VER_FILTER_BLT
		: VIVS_DE_DEST_CONFIG_COMMAND_HOR_FILTER_BLT;
	uint32_t dst_cfg = VIVS_DE_DEST_CONFIG_FORMAT(dst_fmt)
	                 | VIVS_DE_DEST_CONFIG_SWIZZLE(dst_swiz)
	                 | cmd_bit;
	emit1(ctx, VIVS_DE_DEST_CONFIG, dst_cfg);
	ctx->last_dst_cfg = dst_cfg;
	ctx->dst_cfg_valid = 0; /* force re-emit on next standard BitBLT */

	emit1(ctx, VIVS_DE_ROP,
	      VIVS_DE_ROP_ROP_FG(0xCCU) | VIVS_DE_ROP_ROP_BG(0xCCU) |
	      VIVS_DE_ROP_TYPE_ROP2_SOURCE);
	ctx->rop_valid = 1;

	emit_blend_state(ctx, blend, opacity, 0x00FFFFFFU, 0);

	/* Trigger VR FilterBlt (mask bit = 0 so START executes!) */
	emit1(ctx, VIVS_DE_VR_CONFIG,
	      is_vert ? VIVS_DE_VR_CONFIG_START_VERTICAL_BLIT
	              : VIVS_DE_VR_CONFIG_START_HORIZONTAL_BLIT);
}

void gc200_blur_upscale(gc200_ctx_t *ctx,
                        const gc200_surface_t *src,
                        const gc200_surface_t *tmp_h,
                        const gc200_surface_t *dst,
                        int sx, int sy, int sw, int sh,
                        int dx, int dy, int dw, int dh,
                        gc200_kernel_t kernel,
                        gc200_blend_t final_blend, uint8_t opacity)
{
	if (!ctx || !src || !tmp_h || !dst || sw <= 0 || sh <= 0 || dw <= 0 || dh <= 0)
		return;
	if (tmp_h->width < dw || tmp_h->height < sh)
		return;

	/* Pass 1: Horizontal 9-tap filter + X-scale into tmp_h (dw x sh) */
	gc200_set_dest(ctx, tmp_h);
	gc200_load_filter_kernel(ctx, kernel, 0);
	gc200_filter_blit(ctx, src, sx, sy, sw, sh,
	                  0, 0, dw, sh,
	                  0, GC200_BLEND_NONE, 255);

	/* Flush PE2D cache & stall FE so Pass 2 sees Pass 1's DRAM writes */
	gc200_barrier(ctx);

	/* Pass 2: Vertical 9-tap filter + Y-scale into dst with final blend */
	gc200_set_dest(ctx, dst);
	gc200_kernel_t v_kernel = (kernel == GC200_KERNEL_STREAK_H)
		? GC200_KERNEL_GAUSSIAN_SOFT : kernel;
	gc200_load_filter_kernel(ctx, v_kernel, 1);
	gc200_filter_blit(ctx, tmp_h, 0, 0, dw, sh,
	                  dx, dy, dw, dh,
	                  1, final_blend, opacity);
}
