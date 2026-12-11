/*
 * Bare-metal JZ4760B 330 MHz AUX Core PS1 GPU Band Rasterizer (DMAGP1 + VPUTLB)
 *
 * Uses the upper 16 KB of TCSM1 (VA 0xF4004000 / PA 0x132C4000) as a zero-wait
 * DMAGP1 arena:
 *   +0x0000 (8192 B): Framebuffer band strip (320x12, 512x8, or 640x6 RGB555)
 *   +0x2000 (4096 B): 16-slot x 256 B (16B x 16 rows) 2D texture tile cache
 *   +0x3000 ( 512 B): Active CLUT cache (256 x u16)
 *   +0x3200 (2816 B): Display-list DMAGP1 chunk stream buffer (704 u32 words)
 *   +0x3D00 ( 512 B): LitCLUT4[16], tile tags, and DMAGP1 descriptor node
 */
#include <stdint.h>
#include "pcsx_hybrid_proto.h"

/* JZ4760B DMAGP1 (0x13220000): silicon-verified bidirectional DDR2 <-> TCSM1 2D DMA */
#define DMAGP1_DHA   (*(volatile uint32_t *)0x13220000U)
#define DMAGP1_DCS   (*(volatile uint32_t *)0x13220004U)
#define GP_STRD(TST, FRM, TDT) \
	((((uint32_t)(TST) & 0x3FFFU) << 16) | (((uint32_t)(FRM) & 3U) << 14) | ((uint32_t)(TDT) & 0x3FFFU))
#define GP_UNIT(TAG, TRN, NUM) \
	((((uint32_t)(TAG) & 1U) << 31) | (((uint32_t)(TRN) & 0x7FFFU) << 16) | ((uint32_t)(NUM) & 0xFFFFU))

/* Upper 11 KB TCSM1 DMAGP1 Arena (VA 0xF4005400 / PA 0x132C5400) */
#define ARENA_STRIP_VA   ((uint16_t *)0xF4005400U)
#define ARENA_STRIP_PA   0x132C5400U
#define ARENA_STRIP_MAX  5120U /* 320x8, 512x5, 640x4 (exact LCM = 0 wasted bytes!) */

#define ARENA_TCACHE_VA  ((uint8_t *)0xF4006800U)
#define ARENA_TCACHE_PA  0x132C6800U
#define TCACHE_SLOTS     16U   /* 16 x 256B (16B x 16 rows) = 4096B */

#define ARENA_CLUT_VA    ((uint16_t *)0xF4007800U)
#define ARENA_CLUT_PA    0x132C7800U

#define ARENA_DL_VA      ((uint32_t *)0xF4007A00U)
#define ARENA_DL_PA      0x132C7A00U
#define ARENA_DL_WORDS   256U  /* 1024 B chunk buffer */

#define ARENA_LIT4_VA    ((uint32_t *)0xF4007E00U) /* 64 B */
#define ARENA_TAGS_VA    ((uint16_t *)0xF4007E40U) /* 32 B */
#define ARENA_DESC_VA    ((volatile uint32_t *)0xF4007F00U) /* 16 B */
#define ARENA_DESC_PA    0x132C7F00U
#define ARENA_GPU_ST_VA  ((struct aux_gpu_st *)0xF4007F20U) /* 224 B free tail -> saves stack! */

extern void aux_service_spu_mdec(struct aux_hybrid_sram *sram);

#define FIXED_BITS 10
#define i2x(x) ((x) << FIXED_BITS)
#define x2i(x) ((x) >> FIXED_BITS)
#define FixedCeilToInt(x) (((x) + ((1 << FIXED_BITS) - 1)) >> FIXED_BITS)
#define GPU_EXPANDSIGN(x) (((int32_t)(x) << (32 - 11)) >> (32 - 11))
#define GPU_RGB16(rgb) ((uint16_t)((((rgb) & 0xF80000U) >> 9) | (((rgb) & 0xF800U) >> 6) | (((rgb) & 0xF8U) >> 3)))

static inline void gp1_xfer(uint32_t tsa, uint32_t tda, uint32_t src_strd,
                            uint32_t dst_strd, uint32_t row_bytes, uint32_t total_bytes)
{
	/* Strict JZ4760B bus safety: wait for ENDF (bit 2), NEVER write 0x2 */
	while (!(DMAGP1_DCS & 4U)) {}
	ARENA_DESC_VA[0] = tsa;
	ARENA_DESC_VA[1] = tda;
	ARENA_DESC_VA[2] = GP_STRD(src_strd, 0, dst_strd);
	ARENA_DESC_VA[3] = GP_UNIT(1, row_bytes, total_bytes);
	DMAGP1_DHA = ARENA_DESC_PA;
	DMAGP1_DCS = 1U;
	(void)DMAGP1_DHA; /* Read barrier before polling ENDF */
	while (!(DMAGP1_DCS & 4U)) {}
}

struct aux_gpu_st {
	uint32_t vram_phys;
	const uint8_t  *light_lut;
	const uint32_t *inv_tab;
	uint32_t gp1;
	uint32_t texwin_cur;
	uint8_t  texwin[4];
	uint32_t u_msk, v_msk;
	uint32_t tmode;      /* 0=4bpp, 1=8bpp, 2=16bpp */
	uint32_t tba_x;      /* in u16 pixels (0..1023) */
	uint32_t tba_y;      /* in rows (0..511) */
	uint32_t cur_clut;   /* 0xFFFFFFFF = invalid */
	uint32_t cur_clut_sz;/* 32 or 512 */
	int16_t  off_x, off_y;
	int32_t  draw_x0, draw_y0, draw_x1, draw_y1; /* Clipped to current band */
	int32_t  orig_y0, orig_y1;
	uint32_t strip_x0;
	uint32_t strip_w;
	int32_t  band_y0, band_y1;
	uint8_t  blit_mask;
	uint8_t  ilace_mask;
	uint8_t  masking;
	uint8_t  pixel_msb;
	uint8_t  tcache_lru; /* 8-bit 2-way set-associative LRU bitmask */
	uint8_t  y_shift;    /* 1 when ilace_mask==1 (stride-4096 even-row banding), else 0 */
	uint16_t pad_st;
	uint32_t tile_misses;
	uint32_t px_written;
	/* Active per-prim lighting/gouraud/uv state */
	int32_t  u_inc, v_inc;
	uint32_t gCol, gInc;
	uint8_t  r5, g5, b5;
	/* Display list streaming state */
	uint32_t dl_phys;
	uint32_t dl_total;
	uint32_t dl_chunk_base;
	uint32_t dl_chunk_len;
	uint32_t dl_pos;
};

static inline void dl_seek(struct aux_gpu_st *g, uint32_t pos)
{
	g->dl_pos = pos;
}

static void dl_refill(struct aux_gpu_st *g, uint32_t need)
{
	(void)need;
	uint32_t aligned_pos = g->dl_pos & ~3U; /* 16-byte aligned DDR2 source */
	uint32_t rem = g->dl_total - aligned_pos;
	if (rem == 0U) return;
	uint32_t n = (rem > ARENA_DL_WORDS) ? ARENA_DL_WORDS : rem;
	uint32_t bytes = ((n << 2) + 15U) & ~15U;
	if (bytes > (ARENA_DL_WORDS << 2)) bytes = ARENA_DL_WORDS << 2;
	uint32_t src = g->dl_phys + (aligned_pos << 2);
	gp1_xfer(src, ARENA_DL_PA, bytes, bytes, bytes, bytes);
	g->dl_chunk_base = aligned_pos;
	g->dl_chunk_len  = bytes >> 2;
}

static inline const uint32_t *dl_peek(struct aux_gpu_st *g, uint32_t need)
{
	if (g->dl_pos < g->dl_chunk_base || (g->dl_pos - g->dl_chunk_base) + need > g->dl_chunk_len)
		dl_refill(g, need);
	return &ARENA_DL_VA[g->dl_pos - g->dl_chunk_base];
}

static void aux_set_texture(struct aux_gpu_st *g, uint32_t tpage)
{
	g->gp1 = (g->gp1 & ~0x1FFU) | (tpage & 0x1FFU);
	g->texwin[0] &= ~g->texwin[2];
	g->texwin[1] &= ~g->texwin[3];
	uint32_t tmode = (tpage >> 7) & 3U;
	if (tmode == 3U) tmode = 2U;
	g->tmode = tmode;
	g->tba_x = ((tpage & 0x0FU) << 6) + (g->texwin[0] >> (2U - tmode));
	g->tba_y = ((tpage & 0x10U) << 4) + g->texwin[1];
}

static void aux_set_clut(struct aux_gpu_st *g, uint32_t clut_word)
{
	if (g->tmode >= 2U) return; /* 16bpp direct color uses no CLUT */
	uint32_t clut = clut_word & 0x7FFFU;
	uint32_t sz = (g->tmode == 0U) ? 32U : 512U;
	if (g->cur_clut == clut && g->cur_clut_sz >= sz)
		return;
	uint32_t off = clut << 5; /* (clut << 4) * 2 bytes */
	/* Wrap guard within 1 MB VRAM */
	if (off + sz > (1024U * 512U * 2U))
		off &= (1024U * 512U * 2U - 1U);
	gp1_xfer(g->vram_phys + off, ARENA_CLUT_PA, sz, sz, sz, sz);
	g->cur_clut = clut;
	g->cur_clut_sz = sz;
}

static void aux_cmd_ex(struct aux_gpu_st *g, uint32_t cmd_word)
{
	uint32_t num = (cmd_word >> 24) & 7U;
	switch (num) {
	case 1: {
		uint32_t nt = cmd_word & 0x7FFU;
		if ((g->gp1 & 0x7FFU) != nt) {
			g->gp1 = (g->gp1 & ~0x7FFU) | nt;
			aux_set_texture(g, g->gp1);
		}
	} break;
	case 2: {
		if (cmd_word != g->texwin_cur) {
			static const uint8_t tm[32] = {
				255, 7, 15, 7, 31, 7, 15, 7, 63, 7, 15, 7, 31, 7, 15, 7,
				127, 7, 15, 7, 31, 7, 15, 7, 63, 7, 15, 7, 31, 7, 15, 7
			};
			g->texwin_cur = cmd_word;
			g->texwin[0] = (uint8_t)(((cmd_word >> 10) & 0x1FU) << 3);
			g->texwin[1] = (uint8_t)(((cmd_word >> 15) & 0x1FU) << 3);
			g->texwin[2] = tm[cmd_word & 0x1FU];
			g->texwin[3] = tm[(cmd_word >> 5) & 0x1FU];
			g->texwin[0] &= ~g->texwin[2];
			g->texwin[1] &= ~g->texwin[3];
			g->u_msk = ((uint32_t)g->texwin[2] << FIXED_BITS) | ((1U << FIXED_BITS) - 1U);
			g->v_msk = ((uint32_t)g->texwin[3] << FIXED_BITS) | ((1U << FIXED_BITS) - 1U);
			aux_set_texture(g, g->gp1);
		}
	} break;
	case 3:
		g->draw_x0 = (int32_t)(cmd_word & 0x3FFU);
		g->orig_y0 = (int32_t)((cmd_word >> 10) & 0x3FFU);
		g->draw_y0 = (g->orig_y0 > g->band_y0) ? g->orig_y0 : g->band_y0;
		break;
	case 4:
		g->draw_x1 = (int32_t)((cmd_word & 0x3FFU) + 1U);
		g->orig_y1 = (int32_t)(((cmd_word >> 10) & 0x3FFU) + 1U);
		g->draw_y1 = (g->orig_y1 < g->band_y1) ? g->orig_y1 : g->band_y1;
		break;
	case 5:
		g->off_x = (int16_t)GPU_EXPANDSIGN(cmd_word);
		g->off_y = (int16_t)GPU_EXPANDSIGN(cmd_word >> 11);
		break;
	case 6:
		g->masking   = (uint8_t)((cmd_word & 2U) ? 1U : 0U);
		g->pixel_msb = (uint8_t)((cmd_word & 1U) ? 1U : 0U);
		break;
	}
}

/* Slow path: fetch a 16-byte x 16-row (256 B) VRAM tile via DMAGP1 on cache miss */
__attribute__((noinline))
static const uint8_t *tcache_miss(struct aux_gpu_st *g, uint32_t tbx, uint32_t ty, uint16_t key, uint32_t slot)
{
	uint32_t src = g->vram_phys + (ty << 15) + (tbx << 4);
	uint32_t dst = ARENA_TCACHE_PA + (slot << 8);
	gp1_xfer(src, dst, 2048U, 16U, 16U, 256U);
	ARENA_TAGS_VA[slot] = key;
	g->tile_misses++;
	return ARENA_TCACHE_VA + (slot << 8);
}

/* 2-way set-associative 16-slot texture cache lookup (only called on tile boundary crossing!) */
__attribute__((noinline))
static const uint8_t *tcache_get(struct aux_gpu_st *g, uint32_t vram_bx, uint32_t vram_y)
{
	uint32_t tbx = (vram_bx >> 4) & 127U;
	uint32_t ty  = (vram_y >> 4) & 31U;
	uint16_t key = (uint16_t)((ty << 7) | tbx);
	uint32_t set = ((ty * 5U) ^ tbx) & 7U;
	uint32_t s0  = set << 1;
	uint8_t  bit = (uint8_t)(1U << set);
	if (__builtin_expect(ARENA_TAGS_VA[s0] == key, 1)) {
		g->tcache_lru |= bit;
		return ARENA_TCACHE_VA + (s0 << 8);
	}
	if (__builtin_expect(ARENA_TAGS_VA[s0 | 1U] == key, 1)) {
		g->tcache_lru &= (uint8_t)~bit;
		return ARENA_TCACHE_VA + ((s0 | 1U) << 8);
	}
	uint32_t way = (g->tcache_lru & bit) ? 1U : 0U;
	g->tcache_lru ^= bit;
	return tcache_miss(g, tbx, ty, key, s0 | way);
}

/* Exact PS1 semi-transparency blend (matches gpu_unai gpu_inner_blend.h bit-exact!) */
__attribute__((noinline))
static uint16_t aux_blend(uint16_t uSrc, uint16_t uDst, uint32_t bmode)
{
	uDst &= 0x7FFFU;
	uSrc &= 0x7FFFU;
	if (bmode == 0U) {
		return (uint16_t)(((uDst & 0x7BDEU) + (uSrc & 0x7BDEU)) >> 1);
	} else if (bmode == 1U) {
		uint32_t sum = uSrc + uDst;
		uint32_t low = (uSrc ^ uDst) & 0x0421U;
		uint32_t car = (sum - low) & 0x8420U;
		return (uint16_t)((sum - car) | (car - (car >> 5)));
	} else if (bmode == 2U) {
		uint32_t diff = uDst - uSrc + 0x8420U;
		uint32_t low  = (uDst ^ uSrc) & 0x8420U;
		uint32_t bor  = (diff - low) & 0x8420U;
		return (uint16_t)((diff - bor) & (bor - (bor >> 5)));
	} else {
		uSrc = (uint16_t)((uSrc >> 2) & 0x1CE7U);
		uint32_t sum = uSrc + uDst;
		uint32_t low = (uSrc ^ uDst) & 0x0421U;
		uint32_t car = (sum - low) & 0x8420U;
		return (uint16_t)((sum - car) | (car - (car >> 5)));
	}
}

/* Load Base MXU 1.0 xr15 = 0x001F001F once per GPU job (never clobbered by SPU MXU!) */
static inline void aux_mxu_init_clamp(void)
{
	__asm__ __volatile__(
		"lui  $14, 0x001f\n\t"
		"ori  $14, $14, 0x001f\n\t"
		".word 0x700e03ef\n\t" /* S32I2M xr15, $14 */
		: : : "$14"
	);
}

/* Pack BGR555 -> [0 | B5 | G5 | R5] for Base MXU 1.0 Q8MUL */
static inline uint32_t aux_pack_bgr15_mxu(uint16_t c)
{
	return (((uint32_t)c & 0x7C00U) << 6) | (((uint32_t)c & 0x03E0U) << 3) | ((uint32_t)c & 0x1FU);
}

/* Pack 21.11 gCol -> [0 | gB5 | gG5 | gR5] for Base MXU 1.0 Q8MUL */
static inline uint32_t aux_pack_gcol_mxu(uint32_t gCol)
{
	return (((gCol >> 5) & 0x1FU) << 16) | (((gCol >> 16) & 0x1FU) << 8) | (gCol >> 27);
}

/* Exact Base MXU 1.0 Q8MUL 3-channel lighting: min(31, (t * g) >> 4) with ZERO AHB1 LightLUT loads!
 * Verified opcodes matching pcsx4all/src/gpu/gpu_unai/gpu_mxu.S. */
static inline uint16_t aux_light_packed_mxu(uint32_t tex_rgb, uint32_t g_rgb)
{
	uint32_t ob, ogr;
	__asm__ __volatile__(
		"move $8, %2\n\t"
		"move $9, %3\n\t"
		".word 0x700800af\n\t" /* S32I2M xr2, $8 */
		".word 0x700900ef\n\t" /* S32I2M xr3, $9 */
		".word 0x7014c938\n\t" /* Q8MUL  xr4, xr2, xr3, xr5 */
		".word 0x71155135\n\t" /* Q16SLR xr4, xr4, xr5, xr5, 4 */
		".word 0x700fd103\n\t" /* D16MIN xr4, xr4, xr15 */
		".word 0x700fd543\n\t" /* D16MIN xr5, xr5, xr15 */
		".word 0x7009012e\n\t" /* S32M2I xr4, $9 */
		".word 0x700a016e\n\t" /* S32M2I xr5, $10 */
		"move %0, $9\n\t"
		"move %1, $10\n\t"
		: "=&r"(ob), "=&r"(ogr)
		: "r"(tex_rgb), "r"(g_rgb)
		: "$8", "$9", "$10"
	);
	return (uint16_t)((ob << 10) | ((ogr >> 11) & 0x03E0U) | (ogr & 0x001FU));
}

__attribute__((noinline))
static uint16_t aux_light_tex_cold(uint16_t uSrc, uint32_t g_rgb)
{
	return (uint16_t)((uSrc & 0x8000U) | aux_light_packed_mxu(aux_pack_bgr15_mxu(uSrc), g_rgb));
}

static inline uint16_t aux_light_tex(const uint8_t *lut, uint16_t uSrc, uint32_t r5, uint32_t g5, uint32_t b5)
{
	(void)lut;
	return aux_light_tex_cold(uSrc, (b5 << 16) | (g5 << 8) | r5);
}

static inline uint16_t aux_gcol_to_rgb16(uint32_t gCol)
{
	return (uint16_t)(((gCol << 5) & 0x7C00U) | ((gCol >> 11) & 0x03E0U) | (gCol >> 27));
}

static inline uint32_t aux_pack_gcol(uint32_t r, uint32_t g, uint32_t b)
{
	return ((b >> 8) & 0x03FFU) | ((g << 3) & (0x07FFU << 10)) | ((r << 14) & (0x07FFU << 21));
}

static inline uint32_t aux_pack_ginc(int32_t dr, int32_t dg, int32_t db)
{
	uint32_t dr_t = ((uint32_t)(dr << 14)) & (0xFFFFFFFFU << 21);
	if (dr < 0) dr_t += (1U << 21);
	uint32_t dg_t = ((uint32_t)(dg << 3)) & (0xFFFFFFFFU << 10);
	if (dg < 0) dg_t += (1U << 10);
	uint32_t db_t = ((uint32_t)(db >> 8));
	if (db < 0) db_t += 1U;
	return db_t + dg_t + dr_t;
}

static void build_lit_clut4(const struct aux_gpu_st *g)
{
	uint32_t g_rgb = ((uint32_t)g->b5 << 16) | ((uint32_t)g->g5 << 8) | (uint32_t)g->r5;
	for (uint32_t i = 0; i < 16U; i++) {
		uint16_t c = ARENA_CLUT_VA[i];
		if (!c) {
			ARENA_LIT4_VA[i] = 0U;
		} else {
			uint16_t lit = (uint16_t)((c & 0x8000U) | aux_light_packed_mxu(aux_pack_bgr15_mxu(c), g_rgb));
			ARENA_LIT4_VA[i] = 0x10000U | (uint32_t)lit;
		}
	}
}

/* Pre-unpack 4bpp CLUT -> [STP<<31 | 0x01<<24 | B5<<16 | G5<<8 | R5] for 1-lw MXU Gouraud */
static void build_unpacked_clut4(void)
{
	for (uint32_t i = 0; i < 16U; i++) {
		uint16_t c = ARENA_CLUT_VA[i];
		if (!c) {
			ARENA_LIT4_VA[i] = 0U;
		} else {
			ARENA_LIT4_VA[i] = 0x01000000U | (((uint32_t)c & 0x8000U) << 16) | aux_pack_bgr15_mxu(c);
		}
	}
}

/* ============================================================================
 * Hot Inner Span Loops (compiled with -O2 for peak 330 MHz TCSM1 throughput!)
 * ============================================================================ */

__attribute__((noinline))
static void span_flat(uint16_t *dst, int32_t count, uint16_t col, uint32_t pf, uint8_t bmask, int32_t x_abs)
{
	uint16_t msb = (pf & AUX_GPU_PF_PIXELMSB) ? 0x8000U : 0U;
	uint32_t bmode = (pf >> AUX_GPU_PF_BMODE_SH) & 3U;

	if (!(pf & (AUX_GPU_PF_BLEND | AUX_GPU_PF_MASKING | AUX_GPU_PF_BLITMASK))) {
		/* Ultra-fast opaque 32-bit word fill! */
		uint16_t c16 = col | msb;
		if (count > 0 && ((uintptr_t)dst & 2U)) {
			*dst++ = c16;
			count--;
		}
		uint32_t c32 = ((uint32_t)c16 << 16) | c16;
		uint32_t *d32 = (uint32_t *)dst;
		while (count >= 4) {
			d32[0] = c32;
			d32[1] = c32;
			d32 += 2;
			count -= 4;
		}
		while (count >= 2) {
			*d32++ = c32;
			count -= 2;
		}
		dst = (uint16_t *)d32;
		if (count) *dst = c16;
		return;
	}

	uint8_t bm = (pf & AUX_GPU_PF_BLITMASK) ? bmask : 0U;
	uint32_t mask_chk = pf & AUX_GPU_PF_MASKING;
	uint32_t do_blend = pf & AUX_GPU_PF_BLEND;
	uint32_t bit = (uint32_t)(x_abs & 7);
	for (; count > 0; count--, dst++, bit = (bit + 1U) & 7U) {
		if (bm && (bm & (1U << bit))) continue;
		if (mask_chk && (*dst & 0x8000U)) continue;
		uint16_t out = do_blend ? aux_blend(col, *dst, bmode) : col;
		*dst = out | msb;
	}
}

__attribute__((noinline))
static void span_gouraud(uint16_t *dst, int32_t count, uint32_t gCol, uint32_t gInc,
                         uint32_t pf, uint8_t bmask, int32_t x_abs)
{
	uint16_t msb = (pf & AUX_GPU_PF_PIXELMSB) ? 0x8000U : 0U;
	uint32_t bmode = (pf >> AUX_GPU_PF_BMODE_SH) & 3U;
	uint8_t bm = (pf & AUX_GPU_PF_BLITMASK) ? bmask : 0U;
	uint32_t mask_chk = pf & AUX_GPU_PF_MASKING;
	uint32_t do_blend = pf & AUX_GPU_PF_BLEND;
	uint32_t bit = (uint32_t)(x_abs & 7);

	if (!bm && !mask_chk && !do_blend) {
		if (count > 0 && ((uintptr_t)dst & 2U)) {
			*dst++ = aux_gcol_to_rgb16(gCol) | msb;
			gCol += gInc;
			count--;
		}
		uint32_t *d32 = (uint32_t *)dst;
		while (count >= 2) {
			uint32_t p0 = aux_gcol_to_rgb16(gCol) | msb;
			gCol += gInc;
			uint32_t p1 = aux_gcol_to_rgb16(gCol) | msb;
			gCol += gInc;
			*d32++ = (p1 << 16) | p0;
			count -= 2;
		}
		if (count) *(uint16_t *)d32 = aux_gcol_to_rgb16(gCol) | msb;
		return;
	}
	for (; count > 0; count--, dst++, gCol += gInc, bit = (bit + 1U) & 7U) {
		if (bm && (bm & (1U << bit))) continue;
		if (mask_chk && (*dst & 0x8000U)) continue;
		uint16_t c = aux_gcol_to_rgb16(gCol);
		if (do_blend) c = aux_blend(c, *dst, bmode);
		*dst = c | msb;
	}
}

/* Cold general textured span (compiled with -Os so hot -O2 span_tex stays tiny & fast!) */
__attribute__((noinline))
static void span_tex_slow(struct aux_gpu_st *g, uint16_t *dst, int32_t count,
                          uint32_t u, uint32_t v, int32_t u_inc, int32_t v_inc,
                          uint32_t pf, int is_gouraud, int32_t x_abs)
{
	uint32_t u_msk = g->u_msk, v_msk = g->v_msk;
	uint32_t tmode = g->tmode;
	uint32_t tba_bx = g->tba_x << 1;
	uint32_t tba_y  = g->tba_y;
	uint16_t msb = (pf & AUX_GPU_PF_PIXELMSB) ? 0x8000U : 0U;
	uint32_t bmode = (pf >> AUX_GPU_PF_BMODE_SH) & 3U;
	uint8_t bm = (pf & AUX_GPU_PF_BLITMASK) ? g->blit_mask : 0U;
	uint32_t mask_chk = pf & AUX_GPU_PF_MASKING;
	uint32_t do_blend = pf & AUX_GPU_PF_BLEND;
	uint32_t do_light = pf & AUX_GPU_PF_LIGHT;
	uint32_t bit = (uint32_t)(x_abs & 7);
	uint32_t gCol = g->gCol, gInc = g->gInc;
	uint32_t fg = ((uint32_t)g->b5 << 16) | ((uint32_t)g->g5 << 8) | (uint32_t)g->r5;
	uint32_t cur_tkey = 0xFFFFFFFFU;
	const uint8_t *cur_tile = 0;

	for (; count > 0; count--, dst++, u += u_inc, v += v_inc, gCol += gInc, bit = (bit + 1U) & 7U) {
		if (bm && (bm & (1U << bit))) continue;
		if (mask_chk && (*dst & 0x8000U)) continue;

		uint32_t tu = (u & u_msk) >> FIXED_BITS;
		uint32_t tv = (v & v_msk) >> FIXED_BITS;
		uint32_t vy = (tba_y + tv) & 511U;
		uint32_t vbx;
		if (tmode == 0U)      vbx = (tba_bx + (tu >> 1)) & 2047U;
		else if (tmode == 1U) vbx = (tba_bx + tu) & 2047U;
		else                  vbx = (tba_bx + (tu << 1)) & 2047U;

		uint32_t tk = ((vy >> 4) << 7) | (vbx >> 4);
		if (tk != cur_tkey) {
			cur_tile = tcache_get(g, vbx, vy);
			cur_tkey = tk;
		}
		uint32_t toff = ((vy & 15U) << 4) | (vbx & 15U);
		uint16_t c;
		if (tmode == 0U) {
			uint8_t tb = cur_tile[toff];
			uint32_t idx = (tu & 1U) ? (tb >> 4) : (tb & 15U);
			if (!is_gouraud && do_light) {
				uint32_t e = ARENA_LIT4_VA[idx];
				if (!e) continue;
				c = (uint16_t)e;
				uint16_t stp4 = c & 0x8000U;
				if (do_blend && stp4)
					c = aux_blend(c, *dst, bmode);
				*dst = c | stp4 | msb;
				continue;
			}
			c = ARENA_CLUT_VA[idx];
		} else if (tmode == 1U) {
			c = ARENA_CLUT_VA[cur_tile[toff]];
		} else {
			c = *(const uint16_t *)(cur_tile + (toff & ~1U));
		}
		if (!c) continue;

		uint16_t stp = c & 0x8000U;
		if (is_gouraud) {
			c = aux_light_tex_cold(c, aux_pack_gcol_mxu(gCol));
		} else if (do_light) {
			c = aux_light_tex_cold(c, fg);
		}
		if (do_blend && stp)
			c = aux_blend(c, *dst, bmode);
		*dst = c | stp | msb;
	}
}

__attribute__((noinline))
static void span_tex(struct aux_gpu_st *g, uint16_t *dst, int32_t count,
                     uint32_t u, uint32_t v, int32_t u_inc, int32_t v_inc,
                     uint32_t pf, int is_gouraud, int32_t x_abs)
{
	uint32_t tmode = g->tmode;
	uint8_t bm = (pf & AUX_GPU_PF_BLITMASK) ? g->blit_mask : 0U;

	/* Fast paths: opaque, no masking, bm==0 (320px) OR bm==0xAA (640px 2-px stride!) */
	if (!(pf & (AUX_GPU_PF_BLEND | AUX_GPU_PF_MASKING)) && (bm == 0U || bm == 0xAAU) && tmode <= 1U) {
		uint32_t u_msk = g->u_msk, v_msk = g->v_msk;
		uint32_t tba_bx = g->tba_x << 1, tba_y = g->tba_y;
		uint16_t msb = (pf & AUX_GPU_PF_PIXELMSB) ? 0x8000U : 0U;
		uint32_t do_light = pf & AUX_GPU_PF_LIGHT;
		uint32_t gCol = g->gCol, gInc = g->gInc;
		uint32_t cur_tkey = 0xFFFFFFFFU;
		const uint8_t *cur_tile = 0;
		int32_t xstep = 1;
		int32_t ui = u_inc, vi = v_inc;
		uint32_t gi = gInc;
		if (bm == 0xAAU) {
			if (x_abs & 1) {
				dst++; u += u_inc; v += v_inc; gCol += gInc; count--;
			}
			if (count <= 0) return;
			count = (count + 1) >> 1;
			xstep = 2; ui = u_inc << 1; vi = v_inc << 1; gi = gInc << 1;
		}
		if (tmode == 0U) {
			if (!is_gouraud) {
				if (!do_light) {
					const uint16_t *clut = ARENA_CLUT_VA;
					for (; count > 0; count--, dst += xstep, u += ui, v += vi) {
						uint32_t tu = (u & u_msk) >> FIXED_BITS;
						uint32_t tv = (v & v_msk) >> FIXED_BITS;
						uint32_t vbx = (tba_bx + (tu >> 1)) & 2047U;
						uint32_t vy  = (tba_y + tv) & 511U;
						uint32_t tk  = ((vy & 0x1F0U) << 3) | (vbx >> 4);
						if (tk != cur_tkey) { cur_tile = tcache_get(g, vbx, vy); cur_tkey = tk; }
						uint8_t tb = cur_tile[((vy & 15U) << 4) | (vbx & 15U)];
						uint16_t c = clut[(tu & 1U) ? (tb >> 4) : (tb & 15U)];
						if (c) *dst = c | msb;
					}
					return;
				} else {
					const uint32_t *lit4 = ARENA_LIT4_VA;
					for (; count > 0; count--, dst += xstep, u += ui, v += vi) {
						uint32_t tu = (u & u_msk) >> FIXED_BITS;
						uint32_t tv = (v & v_msk) >> FIXED_BITS;
						uint32_t vbx = (tba_bx + (tu >> 1)) & 2047U;
						uint32_t vy  = (tba_y + tv) & 511U;
						uint32_t tk  = ((vy & 0x1F0U) << 3) | (vbx >> 4);
						if (tk != cur_tkey) { cur_tile = tcache_get(g, vbx, vy); cur_tkey = tk; }
						uint8_t tb = cur_tile[((vy & 15U) << 4) | (vbx & 15U)];
						uint32_t entry = lit4[(tu & 1U) ? (tb >> 4) : (tb & 15U)];
						if (entry) *dst = (uint16_t)entry | msb;
					}
					return;
				}
			} else {
				/* 4bpp Gouraud-lit opaque: 1-lw pre-unpacked CLUT + MXU Q8MUL (0 LightLUT loads!) */
				const uint32_t *uclut = ARENA_LIT4_VA;
				for (; count > 0; count--, dst += xstep, u += ui, v += vi, gCol += gi) {
					uint32_t tu = (u & u_msk) >> FIXED_BITS;
					uint32_t tv = (v & v_msk) >> FIXED_BITS;
					uint32_t vbx = (tba_bx + (tu >> 1)) & 2047U;
					uint32_t vy  = (tba_y + tv) & 511U;
					uint32_t tk  = ((vy & 0x1F0U) << 3) | (vbx >> 4);
					if (tk != cur_tkey) { cur_tile = tcache_get(g, vbx, vy); cur_tkey = tk; }
					uint8_t tb = cur_tile[((vy & 15U) << 4) | (vbx & 15U)];
					uint32_t uc = uclut[(tu & 1U) ? (tb >> 4) : (tb & 15U)];
					if (uc) {
						uint16_t c = (uint16_t)((uc >> 16) & 0x8000U) |
						             aux_light_packed_mxu(uc, aux_pack_gcol_mxu(gCol));
						*dst = c | msb;
					}
				}
				return;
			}
		} else {
			/* 8bpp opaque fast paths (unlit / flat-lit MXU / Gouraud-lit MXU!) */
			const uint16_t *clut = ARENA_CLUT_VA;
			if (!is_gouraud && !do_light) {
				for (; count > 0; count--, dst += xstep, u += ui, v += vi) {
					uint32_t tu = (u & u_msk) >> FIXED_BITS;
					uint32_t tv = (v & v_msk) >> FIXED_BITS;
					uint32_t vbx = (tba_bx + tu) & 2047U;
					uint32_t vy  = (tba_y + tv) & 511U;
					uint32_t tk  = ((vy & 0x1F0U) << 3) | (vbx >> 4);
					if (tk != cur_tkey) { cur_tile = tcache_get(g, vbx, vy); cur_tkey = tk; }
					uint16_t c = clut[cur_tile[((vy & 15U) << 4) | (vbx & 15U)]];
					if (c) *dst = c | msb;
				}
				return;
			} else {
				uint32_t fg = ((uint32_t)g->b5 << 16) | ((uint32_t)g->g5 << 8) | (uint32_t)g->r5;
				for (; count > 0; count--, dst += xstep, u += ui, v += vi, gCol += gi) {
					uint32_t tu = (u & u_msk) >> FIXED_BITS;
					uint32_t tv = (v & v_msk) >> FIXED_BITS;
					uint32_t vbx = (tba_bx + tu) & 2047U;
					uint32_t vy  = (tba_y + tv) & 511U;
					uint32_t tk  = ((vy & 0x1F0U) << 3) | (vbx >> 4);
					if (tk != cur_tkey) { cur_tile = tcache_get(g, vbx, vy); cur_tkey = tk; }
					uint16_t c = clut[cur_tile[((vy & 15U) << 4) | (vbx & 15U)]];
					if (c) {
						uint32_t grgb = is_gouraud ? aux_pack_gcol_mxu(gCol) : fg;
						*dst = (uint16_t)((c & 0x8000U) | aux_light_packed_mxu(aux_pack_bgr15_mxu(c), grgb)) | msb;
					}
				}
				return;
			}
		}
	}
	span_tex_slow(g, dst, count, u, v, u_inc, v_inc, pf, is_gouraud, x_abs);
}

/* ============================================================================
 * Primitive Rasterizers (exact 22.10 fixed-point matching gpu_unai)
 * ============================================================================ */

struct aux_vert {
	int32_t x, y;
	uint8_t u, v;
	uint8_t r, g, b;
};

static int tri_sort_and_check(const struct aux_vert *vbuf, int tri_num,
                              const struct aux_vert **vp, const struct aux_gpu_st *g)
{
	const struct aux_vert *t = vbuf + (tri_num ? 1 : 0);
	int lx = (t[0].x <= t[1].x) ? 0 : 1; if (t[2].x < t[lx].x) lx = 2;
	int hx = (t[1].x >= t[0].x) ? 1 : 0; if (t[2].x >= t[hx].x) hx = 2;
	int ly = (t[0].y <= t[1].y) ? 0 : 1; if (t[2].y < t[ly].y) ly = 2;
	int hy = (t[1].y >= t[0].y) ? 1 : 0; if (t[2].y >= t[hy].y) hy = 2;
	if ((t[hx].x - t[lx].x) >= 1024 || (t[hy].y - t[ly].y) >= 512) return 0;
	int clx = (g->draw_x0 > t[lx].x) ? g->draw_x0 : t[lx].x;
	int chx = (g->draw_x1 < t[hx].x) ? g->draw_x1 : t[hx].x;
	int cly = (g->draw_y0 > t[ly].y) ? g->draw_y0 : t[ly].y;
	int chy = (g->draw_y1 < t[hy].y) ? g->draw_y1 : t[hy].y;
	if (clx >= chx || cly >= chy) return 0;
	vp[0] = t + ly;
	vp[1] = t + ((ly + hy) ^ 3);
	vp[2] = t + hy;
	return 1;
}

static inline int32_t mul_inv(int32_t num, uint32_t inv)
{
	uint32_t hi, lo;
	__asm__("mult %2, %3\n\t"
	        "mfhi %0\n\t"
	        "mflo %1"
	        : "=r"(hi), "=r"(lo)
	        : "r"(num), "r"(inv));
	return (int32_t)((hi << 12) | (lo >> 20));
}

__attribute__((noinline))
static uint32_t get_inv_pos(const struct aux_gpu_st *g, int32_t d)
{
	if (d <= 0) return 0U;
	if (d < 256) return g->inv_tab[d];
	return 0x40000000U / (uint32_t)d;
}

struct aux_edge {
	int32_t x, dx, u, du, v, dv, r, dr, g, dg, b, db;
};

__attribute__((noinline))
static void init_left_edge(const struct aux_gpu_st *g, struct aux_edge *e,
                           const struct aux_vert *a, const struct aux_vert *b,
                           int is_tex, int is_gour)
{
	uint32_t iv = get_inv_pos(g, b->y - a->y);
	e->x  = i2x(a->x);
	e->dx = mul_inv(b->x - a->x, iv);
	if (is_tex) {
		e->u  = i2x((int32_t)a->u);
		e->v  = i2x((int32_t)a->v);
		e->du = mul_inv((int32_t)b->u - (int32_t)a->u, iv);
		e->dv = mul_inv((int32_t)b->v - (int32_t)a->v, iv);
	}
	if (is_gour) {
		e->r  = i2x((int32_t)a->r);
		e->g  = i2x((int32_t)a->g);
		e->b  = i2x((int32_t)a->b);
		e->dr = mul_inv((int32_t)b->r - (int32_t)a->r, iv);
		e->dg = mul_inv((int32_t)b->g - (int32_t)a->g, iv);
		e->db = mul_inv((int32_t)b->b - (int32_t)a->b, iv);
	}
}

__attribute__((noinline))
static void draw_poly(struct aux_gpu_st *g, const uint32_t *pkt, uint32_t cmd, uint32_t pf)
{
	int is_tex  = (cmd & 0x04U) ? 1 : 0;
	int is_gour = (cmd & 0x10U) ? 1 : 0;
	int is_quad = (pf & AUX_GPU_PF_QUAD) ? 1 : 0;

	if (is_tex) {
		aux_set_texture(g, pkt[is_gour ? 5 : 4] >> 16);
		aux_set_clut(g, pkt[2] >> 16);
		if (g->tmode == 0U) {
			if (!is_gour && (pf & AUX_GPU_PF_LIGHT)) {
				g->r5 = (uint8_t)((pkt[0] & 0xFFU) >> 3);
				g->g5 = (uint8_t)(((pkt[0] >> 8) & 0xFFU) >> 3);
				g->b5 = (uint8_t)(((pkt[0] >> 16) & 0xFFU) >> 3);
				build_lit_clut4(g);
			} else if (is_gour) {
				build_unpacked_clut4();
			}
		} else if (!is_gour && (pf & AUX_GPU_PF_LIGHT)) {
			g->r5 = (uint8_t)((pkt[0] & 0xFFU) >> 3);
			g->g5 = (uint8_t)(((pkt[0] >> 8) & 0xFFU) >> 3);
			g->b5 = (uint8_t)(((pkt[0] >> 16) & 0xFFU) >> 3);
		}
	}

	uint16_t flat_col = GPU_RGB16(pkt[0]);
	struct aux_vert vbuf[4];
	int vstride = 1 + is_tex + is_gour;
	int nv = is_quad ? 4 : 3;
	for (int i = 0; i < nv; i++) {
		uint32_t xy = pkt[1 + i * vstride];
		vbuf[i].x = GPU_EXPANDSIGN(xy & 0xFFFFU) + g->off_x;
		vbuf[i].y = GPU_EXPANDSIGN(xy >> 16) + g->off_y;
		if (is_tex) {
			uint32_t uv = pkt[2 + i * vstride];
			vbuf[i].u = (uint8_t)(uv & 0xFFU);
			vbuf[i].v = (uint8_t)((uv >> 8) & 0xFFU);
		}
		if (is_gour) {
			uint32_t c = pkt[i * vstride];
			vbuf[i].r = (uint8_t)(c & 0xFFU);
			vbuf[i].g = (uint8_t)((c >> 8) & 0xFFU);
			vbuf[i].b = (uint8_t)((c >> 16) & 0xFFU);
		}
	}

	int passes = is_quad ? 2 : 1;
	for (int pass = 0; pass < passes; pass++) {
		const struct aux_vert *vp[3];
		if (!tri_sort_and_check(vbuf, pass, vp, g)) continue;

		int32_t x0 = vp[0]->x, y0 = vp[0]->y;
		int32_t x1 = vp[1]->x, y1 = vp[1]->y;
		int32_t x2 = vp[2]->x, y2 = vp[2]->y;
		int32_t ya_t = y2 - y0, yb_t = y2 - y1;
		int32_t dx = (x2 - x1) * ya_t - (x2 - x0) * yb_t;
		int32_t dx_abs = (dx < 0) ? -dx : dx;

		int32_t du4 = 0, dv4 = 0, dr4 = 0, dg4 = 0, db4 = 0;
		if ((is_tex || is_gour) && dx_abs) {
			uint32_t inv_dx = get_inv_pos(g, dx_abs);
			if (is_tex) {
				int32_t du = ((int32_t)vp[2]->u - (int32_t)vp[1]->u) * ya_t - ((int32_t)vp[2]->u - (int32_t)vp[0]->u) * yb_t;
				int32_t dv = ((int32_t)vp[2]->v - (int32_t)vp[1]->v) * ya_t - ((int32_t)vp[2]->v - (int32_t)vp[0]->v) * yb_t;
				if (dx < 0) { du = -du; dv = -dv; }
				du4 = mul_inv(du, inv_dx);
				dv4 = mul_inv(dv, inv_dx);
			}
			if (is_gour) {
				int32_t dr = ((int32_t)vp[2]->r - (int32_t)vp[1]->r) * ya_t - ((int32_t)vp[2]->r - (int32_t)vp[0]->r) * yb_t;
				int32_t dg = ((int32_t)vp[2]->g - (int32_t)vp[1]->g) * ya_t - ((int32_t)vp[2]->g - (int32_t)vp[0]->g) * yb_t;
				int32_t db = ((int32_t)vp[2]->b - (int32_t)vp[1]->b) * ya_t - ((int32_t)vp[2]->b - (int32_t)vp[0]->b) * yb_t;
				if (dx < 0) { dr = -dr; dg = -dg; db = -db; }
				dr4 = mul_inv(dr, inv_dx);
				dg4 = mul_inv(dg, inv_dx);
				db4 = mul_inv(db, inv_dx);
				g->gInc = aux_pack_ginc(dr4, dg4, db4);
			}
		}

		struct aux_edge e;
		int32_t x4 = 0, dx4 = 0;

		for (int loop0 = 2; loop0; loop0--) {
			int32_t ya, yb;
			if (loop0 == 2) {
				ya = y0; yb = y1;
				x4 = i2x(x0);
				if (dx < 0) {
					init_left_edge(g, &e, vp[0], vp[2], is_tex, is_gour);
					dx4 = mul_inv(x1 - x0, get_inv_pos(g, y1 - y0));
				} else {
					init_left_edge(g, &e, vp[0], vp[1], is_tex, is_gour);
					dx4 = mul_inv(x2 - x0, get_inv_pos(g, y2 - y0));
				}
			} else {
				if (y1 == y2) break;
				ya = y1; yb = y2;
				int32_t dy = y1 - y0;
				if (dx < 0) {
					e.x = i2x(x0) + e.dx * dy;
					if (is_tex)  { e.u = i2x((int32_t)vp[0]->u) + e.du * dy; e.v = i2x((int32_t)vp[0]->v) + e.dv * dy; }
					if (is_gour) { e.r = i2x((int32_t)vp[0]->r) + e.dr * dy; e.g = i2x((int32_t)vp[0]->g) + e.dg * dy; e.b = i2x((int32_t)vp[0]->b) + e.db * dy; }
					x4 = i2x(x1);
					dx4 = mul_inv(x2 - x1, get_inv_pos(g, y2 - y1));
				} else {
					init_left_edge(g, &e, vp[1], vp[2], is_tex, is_gour);
					x4 = i2x(x0) + dx4 * dy;
				}
			}

			int32_t ymin = g->draw_y0, ymax = g->draw_y1;
			if (ya < ymin) {
				int32_t skip = ymin - ya;
				e.x += e.dx * skip; x4 += dx4 * skip;
				if (is_tex)  { e.u += e.du * skip; e.v += e.dv * skip; }
				if (is_gour) { e.r += e.dr * skip; e.g += e.dg * skip; e.b += e.db * skip; }
				ya = ymin;
			}
			if (yb > ymax) yb = ymax;
			if (ya >= yb) continue;

			int32_t xmin = g->draw_x0, xmax = g->draw_x1;
			uint32_t ys = g->y_shift;
			if (ys && (ya & 1)) {
				e.x += e.dx; x4 += dx4;
				if (is_tex)  { e.u += e.du; e.v += e.dv; }
				if (is_gour) { e.r += e.dr; e.g += e.dg; e.b += e.db; }
				ya++;
				if (ya >= yb) continue;
			}
			int32_t ystep = 1 << ys;
			uint16_t *row_ptr = ARENA_STRIP_VA + ((uint32_t)(ya - g->band_y0) >> ys) * g->strip_w;
			for (int32_t y = ya; y < yb; y += ystep, row_ptr += g->strip_w) {
				if (ys || !(y & g->ilace_mask)) {
					int32_t xa = FixedCeilToInt(e.x);
					int32_t xb = FixedCeilToInt(x4);
					if (xb > xmax) xb = xmax;
					if (xb > xa && xb > xmin) {
						int32_t itmp = i2x(xa) - e.x;
						int32_t xclip = (xmin > xa) ? (xmin - xa) : 0;
						if (xclip) xa = xmin;
						int32_t cnt = xb - xa;
						uint16_t *dst = row_ptr + (xa - (int32_t)g->strip_x0);
						if (!is_tex && !is_gour) {
							span_flat(dst, cnt, flat_col, pf & ~AUX_GPU_PF_BLITMASK, 0U, xa);
						} else if (!is_tex) {
							int32_t r4 = e.r + ((dr4 * itmp) >> FIXED_BITS) + (1 << (FIXED_BITS - 1)) + dr4 * xclip;
							int32_t g4 = e.g + ((dg4 * itmp) >> FIXED_BITS) + (1 << (FIXED_BITS - 1)) + dg4 * xclip;
							int32_t b4 = e.b + ((db4 * itmp) >> FIXED_BITS) + (1 << (FIXED_BITS - 1)) + db4 * xclip;
							span_gouraud(dst, cnt, aux_pack_gcol((uint32_t)r4, (uint32_t)g4, (uint32_t)b4),
							             g->gInc, pf & ~AUX_GPU_PF_BLITMASK, 0U, xa);
						} else {
							uint32_t u = (uint32_t)(e.u + ((du4 * itmp) >> FIXED_BITS) + (1 << (FIXED_BITS - 1)) + du4 * xclip);
							uint32_t v = (uint32_t)(e.v + ((dv4 * itmp) >> FIXED_BITS) + (1 << (FIXED_BITS - 1)) + dv4 * xclip);
							if (is_gour) {
								int32_t r4 = e.r + ((dr4 * itmp) >> FIXED_BITS) + (1 << (FIXED_BITS - 1)) + dr4 * xclip;
								int32_t g4 = e.g + ((dg4 * itmp) >> FIXED_BITS) + (1 << (FIXED_BITS - 1)) + dg4 * xclip;
								int32_t b4 = e.b + ((db4 * itmp) >> FIXED_BITS) + (1 << (FIXED_BITS - 1)) + db4 * xclip;
								g->gCol = aux_pack_gcol((uint32_t)r4, (uint32_t)g4, (uint32_t)b4);
							}
							span_tex(g, dst, cnt, u, v, du4, dv4, pf, is_gour, xa);
						}
					}
				}
				e.x += (e.dx << ys); x4 += (dx4 << ys);
				if (is_tex)  { e.u += (e.du << ys); e.v += (e.dv << ys); }
				if (is_gour) { e.r += (e.dr << ys); e.g += (e.dg << ys); e.b += (e.db << ys); }
			}
		}
	}
}

__attribute__((noinline))
static void draw_tile(struct aux_gpu_st *g, const uint32_t *pkt, uint32_t pf)
{
	int32_t x0 = GPU_EXPANDSIGN((int16_t)(pkt[1] & 0xFFFFU) + g->off_x);
	int32_t y0 = GPU_EXPANDSIGN((int16_t)(pkt[1] >> 16) + g->off_y);
	int32_t x1 = x0 + (int32_t)(pkt[2] & 0x3FFU);
	int32_t y1 = y0 + (int32_t)((pkt[2] >> 16) & 0x1FFU);
	if (y0 < g->draw_y0) y0 = g->draw_y0;
	if (y1 > g->draw_y1) y1 = g->draw_y1;
	uint32_t ys = g->y_shift;
	if (ys && (y0 & 1)) y0++;
	if (y1 <= y0) return;
	if (x0 < g->draw_x0) x0 = g->draw_x0;
	if (x1 > g->draw_x1) x1 = g->draw_x1;
	int32_t cnt = x1 - x0;
	if (cnt <= 0) return;
	uint16_t col = GPU_RGB16(pkt[0]);
	int32_t ystep = 1 << ys;
	uint16_t *row = ARENA_STRIP_VA + ((uint32_t)(y0 - g->band_y0) >> ys) * g->strip_w + (x0 - (int32_t)g->strip_x0);
	for (int32_t y = y0; y < y1; y += ystep, row += g->strip_w) {
		if (ys || !(y & g->ilace_mask))
			span_flat(row, cnt, col, pf & ~AUX_GPU_PF_BLITMASK, 0, x0);
	}
}

__attribute__((noinline))
static void draw_sprite(struct aux_gpu_st *g, const uint32_t *pkt, uint32_t pf)
{
	aux_set_clut(g, pkt[2] >> 16);
	int32_t x0 = GPU_EXPANDSIGN((int16_t)(pkt[1] & 0xFFFFU) + g->off_x);
	int32_t y0 = GPU_EXPANDSIGN((int16_t)(pkt[1] >> 16) + g->off_y);
	int32_t x1 = x0 + (int32_t)(pkt[3] & 0x3FFU);
	int32_t y1 = y0 + (int32_t)((pkt[3] >> 16) & 0x1FFU);
	uint32_t u0 = pkt[2] & 0xFFU;
	uint32_t v0 = (pkt[2] >> 8) & 0xFFU;
	if (y0 < g->draw_y0) { v0 += (uint32_t)(g->draw_y0 - y0); y0 = g->draw_y0; }
	if (y1 > g->draw_y1) y1 = g->draw_y1;
	uint32_t ys = g->y_shift;
	if (ys && (y0 & 1)) { y0++; v0++; }
	if (y1 <= y0) return;
	if (x0 < g->draw_x0) { u0 += (uint32_t)(g->draw_x0 - x0); x0 = g->draw_x0; }
	if (x1 > g->draw_x1) x1 = g->draw_x1;
	int32_t cnt = x1 - x0;
	if (cnt <= 0) return;
	uint32_t do_light = pf & AUX_GPU_PF_LIGHT;
	if (do_light) {
		g->r5 = (uint8_t)((pkt[0] & 0xFFU) >> 3);
		g->g5 = (uint8_t)(((pkt[0] >> 8) & 0xFFU) >> 3);
		g->b5 = (uint8_t)(((pkt[0] >> 16) & 0xFFU) >> 3);
		if (g->tmode == 0U) build_lit_clut4(g);
	}
	int32_t ystep = 1 << ys;
	uint16_t *row = ARENA_STRIP_VA + ((uint32_t)(y0 - g->band_y0) >> ys) * g->strip_w + (x0 - (int32_t)g->strip_x0);

	for (int32_t y = y0; y < y1; y += ystep, v0 += (uint32_t)ystep, row += g->strip_w) {
		if (ys || !(y & g->ilace_mask))
			span_tex(g, row, cnt, i2x(u0), i2x(v0), i2x(1), 0, pf & ~AUX_GPU_PF_BLITMASK, 0, x0);
	}
}

static void draw_clear(struct aux_gpu_st *g, const uint32_t *pkt)
{
	int32_t x0 = (int32_t)(pkt[1] & 0x3F0U);
	int32_t y0 = (int32_t)((pkt[1] >> 16) & 0x1FFU);
	int32_t w  = (int32_t)(((pkt[2] & 0x3FFU) + 0xFU) & ~0xFU);
	int32_t h  = (int32_t)((pkt[2] >> 16) & 0x1FFU);
	int32_t x1 = x0 + w;
	int32_t y1 = y0 + h;
	if (y0 < g->band_y0) y0 = g->band_y0;
	if (y1 > g->band_y1) y1 = g->band_y1;
	uint32_t ys = g->y_shift;
	if (ys && (y0 & 1)) y0++;
	if (y1 <= y0) return;
	int32_t sx0 = (int32_t)g->strip_x0, sx1 = sx0 + (int32_t)g->strip_w;
	if (x0 < sx0) x0 = sx0;
	if (x1 > sx1) x1 = sx1;
	int32_t cnt = x1 - x0;
	if (cnt <= 0) return;
	uint16_t col = GPU_RGB16(pkt[0]);
	int32_t ystep = 1 << ys;
	uint16_t *row = ARENA_STRIP_VA + ((uint32_t)(y0 - g->band_y0) >> ys) * g->strip_w + (x0 - sx0);
	for (int32_t y = y0; y < y1; y += ystep, row += g->strip_w)
		span_flat(row, cnt, col, 0U, 0U, x0);
}

__attribute__((noinline))
static void draw_line(struct aux_gpu_st *g, const uint32_t *pkt, int is_gour, uint32_t pf)
{
	int32_t x0 = GPU_EXPANDSIGN(pkt[1] & 0xFFFFU) + g->off_x;
	int32_t y0 = GPU_EXPANDSIGN(pkt[1] >> 16) + g->off_y;
	uint32_t p2 = pkt[is_gour ? 3 : 2];
	int32_t x1 = GPU_EXPANDSIGN(p2 & 0xFFFFU) + g->off_x;
	int32_t y1 = GPU_EXPANDSIGN(p2 >> 16) + g->off_y;
	int32_t dx = x1 - x0, dy = y1 - y0;
	int32_t ax = (dx < 0) ? -dx : dx;
	int32_t ay = (dy < 0) ? -dy : dy;
	if (ax >= 1024 || ay >= 512) return;
	int32_t steps = (ax > ay) ? ax : ay;
	if (steps == 0) steps = 1;
	uint32_t iv = get_inv_pos(g, steps);
	int32_t ix = mul_inv(dx, iv), iy = mul_inv(dy, iv);
	int32_t cx = i2x(x0), cy = i2x(y0);
	uint16_t col = GPU_RGB16(pkt[0]);
	uint32_t bmode = (pf >> AUX_GPU_PF_BMODE_SH) & 3U;
	uint16_t msb = (pf & AUX_GPU_PF_PIXELMSB) ? 0x8000U : 0U;
	int32_t r0 = (int32_t)(pkt[0] & 0xFFU) << FIXED_BITS;
	int32_t g0 = (int32_t)((pkt[0] >> 8) & 0xFFU) << FIXED_BITS;
	int32_t b0 = (int32_t)((pkt[0] >> 16) & 0xFFU) << FIXED_BITS;
	int32_t dr = 0, dg = 0, db = 0;
	if (is_gour) {
		dr = mul_inv((int32_t)(pkt[2] & 0xFFU) - (int32_t)(pkt[0] & 0xFFU), iv);
		dg = mul_inv((int32_t)((pkt[2] >> 8) & 0xFFU) - (int32_t)((pkt[0] >> 8) & 0xFFU), iv);
		db = mul_inv((int32_t)((pkt[2] >> 16) & 0xFFU) - (int32_t)((pkt[0] >> 16) & 0xFFU), iv);
	}
	uint32_t ys = g->y_shift;
	for (int32_t i = 0; i <= steps; i++, cx += ix, cy += iy) {
		int32_t px = x2i(cx), py = x2i(cy);
		if (px >= g->draw_x0 && px < g->draw_x1 && py >= g->draw_y0 && py < g->draw_y1 && (!ys || !(py & 1))) {
			uint16_t *dst = ARENA_STRIP_VA + ((uint32_t)(py - g->band_y0) >> ys) * g->strip_w + (px - (int32_t)g->strip_x0);
			if (!(pf & AUX_GPU_PF_MASKING) || !(*dst & 0x8000U)) {
				uint16_t c = is_gour ? (uint16_t)(((b0 >> (FIXED_BITS + 3)) << 10) | ((g0 >> (FIXED_BITS + 3)) << 5) | (r0 >> (FIXED_BITS + 3))) : col;
				if (pf & AUX_GPU_PF_BLEND) c = aux_blend(c, *dst, bmode);
				*dst = c | msb;
			}
		}
		if (is_gour) { r0 += dr; g0 += dg; b0 += db; }
	}
}

void process_gpu_job(struct aux_hybrid_sram *sram)
{
	struct aux_gpu_job *job = &sram->gpu_job;
	struct aux_gpu_st *gp = ARENA_GPU_ST_VA;
	uint32_t i;

	uint32_t sx0 = job->strip_x0 & ~1U;
	uint32_t sx1 = (job->strip_x1 + 1U) & ~1U;
	if (sx1 <= sx0 || job->band_y1 <= job->band_y0 || job->dl_words == 0) {
		job->aux_bands_done = 0;
		job->aux_prims_done = 0;
		job->aux_tile_miss  = 0;
		return;
	}
	uint32_t strip_w = sx1 - sx0;
	if (strip_w > 640U) strip_w = 640U;
	uint32_t row_bytes = strip_w << 1;
	uint32_t max_rows = ARENA_STRIP_MAX / row_bytes;
	if (max_rows > 16U) max_rows = 16U;
	if (max_rows == 0U) return;

	/* Load MXU xr15 = 0x001F001F once per GPU job for 0-load Q8MUL RGB lighting */
	aux_mxu_init_clamp();

	/* Invalidate 2-way texture tile cache & CLUT cache once per job (persists across all bands!) */
	for (i = 0; i < TCACHE_SLOTS; i++)
		ARENA_TAGS_VA[i] = 0xFFFFU;

	uint32_t y_shift = (job->ilace_mask == 1U) ? 1U : 0U;
	uint32_t y_step  = 1U << y_shift;
	uint32_t vram_strd = 2048U << y_shift; /* 4096 B stride skips odd rows in 480i! */
	int32_t  start_y = y_shift ? ((job->band_y0 + 1) & ~1) : job->band_y0;
	int32_t  band_span = (int32_t)(max_rows << y_shift);

	gp->vram_phys     = job->vram_phys;
	gp->light_lut     = sram->LightLUT;
	gp->inv_tab       = sram->inv_tab;
	gp->cur_clut      = 0xFFFFFFFFU;
	gp->cur_clut_sz   = 0U;
	gp->strip_x0      = sx0;
	gp->strip_w       = strip_w;
	gp->blit_mask     = job->blit_mask;
	gp->ilace_mask    = job->ilace_mask;
	gp->tcache_lru    = 0U;
	gp->y_shift       = (uint8_t)y_shift;
	gp->tile_misses   = 0U;
	gp->px_written    = 0U;
	gp->dl_phys       = job->dl_phys;
	gp->dl_total      = job->dl_words;
	gp->dl_chunk_base = 0xFFFFFFFFU;
	gp->dl_chunk_len  = 0U;
	gp->dl_pos        = 0U;

	int32_t init_dx0 = (int32_t)job->init_draw_x0;
	int32_t init_dx1 = (int32_t)job->init_draw_x1;
	if (init_dx0 < (int32_t)sx0) init_dx0 = (int32_t)sx0;
	if (init_dx1 > (int32_t)(sx0 + strip_w)) init_dx1 = (int32_t)(sx0 + strip_w);

	uint32_t bands = 0, prims = 0;
	for (int32_t by0 = start_y; by0 < job->band_y1; by0 += band_span) {
		/* Preemptively service any waiting SPU/MDEC job (~0.5ms latency, zero SPU stall!) */
		if (sram->spu_done != sram->spu_submit)
			aux_service_spu_mdec(sram);

		int32_t by1 = by0 + band_span;
		if (by1 > job->band_y1) by1 = job->band_y1;
		uint32_t rows = (uint32_t)((by1 - by0 + (int32_t)y_step - 1) >> y_shift);
		if (rows == 0U) break;
		uint32_t total_bytes = rows * row_bytes;
		uint32_t vram_band_pa = gp->vram_phys + ((uint32_t)by0 << 11) + (sx0 << 1);

		/* 1. DMAGP1 2D-pull VRAM band strip (stride 2048 or 4096 -> row_bytes) into TCSM1! */
		gp1_xfer(vram_band_pa, ARENA_STRIP_PA, vram_strd, row_bytes, row_bytes, total_bytes);

		/* 2. Reset initial GP0 draw state for this band */
		gp->band_y0    = by0;
		gp->band_y1    = by1;
		gp->gp1        = job->init_gp1;
		gp->texwin_cur = 0xFFFFFFFFU;
		aux_cmd_ex(gp, job->init_texwin);
		aux_set_texture(gp, gp->gp1);
		gp->off_x      = job->init_off_x;
		gp->off_y      = job->init_off_y;
		gp->draw_x0    = init_dx0;
		gp->draw_x1    = init_dx1;
		gp->orig_y0    = job->init_draw_y0;
		gp->orig_y1    = job->init_draw_y1;
		gp->draw_y0    = (gp->orig_y0 > by0) ? gp->orig_y0 : by0;
		gp->draw_y1    = (gp->orig_y1 < by1) ? gp->orig_y1 : by1;
		gp->masking    = job->init_masking;
		gp->pixel_msb  = job->init_msb;

		/* 3. Walk display list, skipping non-intersecting prims in 4 cycles */
		dl_seek(gp, 0U);
		while (gp->dl_pos < gp->dl_total) {
			uint32_t w0 = *dl_peek(gp, 1U);
			if (w0 == 0U) break;
			if ((w0 & 0xF0000000U) == 0xE0000000U) {
				/* Raw GP0 0xE1..0xE6 state command (1 word) */
				aux_cmd_ex(gp, w0);
				gp->dl_pos++;
				continue;
			}
			uint32_t nwords = (w0 >> 16) & 0x3FU;
			uint32_t pf     = (w0 >> 8) & 0xFFU;
			uint32_t cmd    = w0 & 0xFFU;
			const uint32_t *hdr = dl_peek(gp, 2U);
			uint32_t ybox = hdr[1];
			int32_t pymin = (int32_t)(ybox >> 16);
			int32_t pymax = (int32_t)(ybox & 0xFFFFU);
			gp->dl_pos += 2U;
			if (pymax <= by0 || pymin >= by1) {
				gp->dl_pos += nwords;
				continue;
			}
			const uint32_t *pkt = dl_peek(gp, nwords);
			if (cmd == 0x02U) {
				draw_clear(gp, pkt);
			} else if (cmd >= 0x20U && cmd <= 0x3FU) {
				draw_poly(gp, pkt, cmd, pf);
			} else if (cmd >= 0x60U && cmd <= 0x63U) {
				draw_tile(gp, pkt, pf);
			} else if (cmd >= 0x64U && cmd <= 0x67U) {
				draw_sprite(gp, pkt, pf);
			} else if (cmd >= 0x40U && cmd <= 0x5FU) {
				draw_line(gp, pkt, (cmd & 0x10U) ? 1 : 0, pf);
			}
			gp->dl_pos += nwords;
			prims++;
		}

		/* 4. DMAGP1 2D-push finished band strip (stride row_bytes -> 2048 or 4096) back to DDR2 VRAM! */
		gp1_xfer(ARENA_STRIP_PA, vram_band_pa, row_bytes, vram_strd, row_bytes, total_bytes);
		bands++;
	}

	job->aux_bands_done = bands;
	job->aux_prims_done = prims;
	job->aux_tile_miss  = gp->tile_misses;
	job->pad0           = gp->px_written;
}
