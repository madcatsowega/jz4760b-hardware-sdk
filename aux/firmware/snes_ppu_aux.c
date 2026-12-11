/*
 * Bare-metal JZ4760B 330 MHz AUX Core SNES S-PPU Async Full-Frame Multi-Band Rasterizer
 * (Phase 2: DMAGP1 + VPUTLB + MXU 1.0 + Persistent 128-Slot TileCache across TCSM1+TCSM0)
 *
 * Upper 11,520 B TCSM1 DMAGP1 Arena (VA 0xF4005300 / PA 0x132C5300):
 *   +0x0000 (  16 B): guard pad
 *   +0x0010 (2048 B): ARENA_SCREEN (256 x 4 RGB565 Main Screen; also staging between bands!)
 *   +0x0810 (  16 B): guard pad
 *   +0x0820 (2048 B): ARENA_SUBSCR (256 x 4 RGB565 Sub Screen)
 *   +0x1020 (  16 B): guard pad
 *   +0x1030 (1024 B): ARENA_ZBUF   (256 x 4 Main ZBuffer)
 *   +0x1430 (  16 B): guard pad
 *   +0x1440 (1024 B): ARENA_SUBZ   (256 x 4 Sub ZBuffer)
 *   +0x1840 (  16 B): guard pad
 *   +0x1850 (  48 B): pad to 0x1880
 *   +0x1880 (4096 B): ARENA_TCACHE_LO (64 x 64B decoded tiles 0..63 OR 32 x 128B Mode 7 blocks)
 *   +0x2880 ( 128 B): ARENA_TMAP      (2 x 32 u16 BG tilemap rows: b1 + b2)
 *   +0x2900 ( 288 B): ARENA_OBJLN     (4 x 68B aux_snes_obj_line + pad)
 *   +0x2A20 ( 128 B): ARENA_LDATA     (4 x 16B LineData + 4 x 12B LineMatrixData + pad)
 *   +0x2AA0 (  64 B): ARENA_RAW       (raw VRAM tile DMA staging: 16/32/64B)
 *   +0x2AE0 ( 512 B): ARENA_DCMAP     (256 x u16 active DirectColourMap row)
 *   +0x2CE0 (  16 B): ARENA_DESC      (DMAGP1 4-word 2D-DMA descriptor node)
 *
 * Upper 5,120 B of 16 KB TCSM0 (0x132B2C00..0x132B3FFF, zero-wait SRAM):
 *   tcache_tags[128]  (512 B): persistent tile/Mode 7 cache tags across bands & frames
 *   tcache_blank[128] (128 B): persistent blank-tile flags
 *   tcache_hi[64][64] (4096 B): decoded tiles 64..127 (total 128 decoded tiles = 8 KB!)
 */
#include <stdint.h>
#include <stddef.h>
#include "snes_hybrid_proto.h"

#ifdef SNES_PPU_AUX_HOST_TEST
#include <string.h>
extern uint8_t *g_host_ddr2_base;
extern uint8_t  g_host_arena[11520];
extern struct aux_snes_tcsm0 g_host_tcsm0;
#define ARENA_BASE_VA ((uintptr_t)g_host_arena)
#define ARENA_BASE_PA AUX_SNES_ARENA_PA
#define TCSM0_PTR     (&g_host_tcsm0)
static inline void gp1_xfer(uint32_t tsa, uint32_t tda, uint32_t src_strd,
                            uint32_t dst_strd, uint32_t row_bytes, uint32_t total_bytes)
{
	uint32_t rows = (row_bytes > 0) ? (total_bytes / row_bytes) : 0;
	const uint8_t *src = (tsa >= ARENA_BASE_PA && tsa < ARENA_BASE_PA + 11520U)
	                   ? (g_host_arena + (tsa - ARENA_BASE_PA))
	                   : (g_host_ddr2_base + tsa);
	uint8_t *dst       = (tda >= ARENA_BASE_PA && tda < ARENA_BASE_PA + 11520U)
	                   ? (g_host_arena + (tda - ARENA_BASE_PA))
	                   : (g_host_ddr2_base + tda);
	for (uint32_t r = 0; r < rows; r++) {
		memcpy(dst + r * dst_strd, src + r * src_strd, row_bytes);
	}
}
#else
/* JZ4760B DMAGP1 (0x13220000): silicon-verified bidirectional DDR2 <-> TCSM1 2D DMA */
#define DMAGP1_DHA   (*(volatile uint32_t *)0x13220000U)
#define DMAGP1_DCS   (*(volatile uint32_t *)0x13220004U)
#define GP_STRD(TST, FRM, TDT) \
	((((uint32_t)(TST) & 0x3FFFU) << 16) | (((uint32_t)(FRM) & 3U) << 14) | ((uint32_t)(TDT) & 0x3FFFU))
#define GP_UNIT(TAG, TRN, NUM) \
	((((uint32_t)(TAG) & 1U) << 31) | (((uint32_t)(TRN) & 0x7FFFU) << 16) | ((uint32_t)(NUM) & 0xFFFFU))

#define ARENA_BASE_VA AUX_SNES_ARENA_VA
#define ARENA_BASE_PA AUX_SNES_ARENA_PA
#define ARENA_DESC_VA ((volatile uint32_t *)(ARENA_BASE_VA + 0x2CE0U))
#define ARENA_DESC_PA (ARENA_BASE_PA + 0x2CE0U)
#define TCSM0_PTR     ((struct aux_snes_tcsm0 *)AUX_SNES_TCSM0_ADDR)

__attribute__((noinline))
static void gp1_xfer(uint32_t tsa, uint32_t tda, uint32_t src_strd,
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

/* Silicon-verified MXU 1.0 4-pixel RGB565 subtract kernels from snes_tile_mxu_aux.S */
extern void snes_sub_4px_mem_mxu(uint16_t *dst, const uint16_t *sub, uint32_t p01, uint32_t p23);
extern void snes_sub1_2_4px_mem_mxu(uint16_t *dst, const uint16_t *sub, uint32_t p01, uint32_t p23);
extern void aux_poll_dsp(void);
#endif

/* Arena VA / PA pointers (all within 11,520 B upper TCSM1) */
#define ARENA_SCREEN_VA    ((uint16_t *)(ARENA_BASE_VA + 0x0010U))
#define ARENA_SCREEN_PA    (ARENA_BASE_PA + 0x0010U)
#define ARENA_SUBSCR_VA    ((uint16_t *)(ARENA_BASE_VA + 0x0820U))
#define ARENA_ZBUF_VA      ((uint8_t  *)(ARENA_BASE_VA + 0x1030U))
#define ARENA_SUBZ_VA      ((uint8_t  *)(ARENA_BASE_VA + 0x1440U))

#define ARENA_TCACHE_VA    ((uint8_t  *)(ARENA_BASE_VA + 0x1880U))
#define ARENA_TCACHE_PA    (ARENA_BASE_PA + 0x1880U)
#define ARENA_TMAP_VA      ((uint16_t *)(ARENA_BASE_VA + 0x2880U))
#define ARENA_TMAP_PA      (ARENA_BASE_PA + 0x2880U)
#define ARENA_OBJLN_VA     ((struct aux_snes_obj_line *)(ARENA_BASE_VA + 0x2900U))
#define ARENA_OBJLN_PA     (ARENA_BASE_PA + 0x2900U)
#define ARENA_LDATA_VA     ((struct aux_snes_line_data *)(ARENA_BASE_VA + 0x2A20U))
#define ARENA_LDATA_PA     (ARENA_BASE_PA + 0x2A20U)
#define ARENA_LMAT_VA      ((struct aux_snes_line_matrix *)(ARENA_BASE_VA + 0x2A60U))
#define ARENA_LMAT_PA      (ARENA_BASE_PA + 0x2A60U)
#define ARENA_RAW_VA       ((uint8_t  *)(ARENA_BASE_VA + 0x2AA0U))
#define ARENA_RAW_PA       (ARENA_BASE_PA + 0x2AA0U)
#define ARENA_DCMAP_VA     ((uint16_t *)(ARENA_BASE_VA + 0x2AE0U))
#define ARENA_DCMAP_PA     (ARENA_BASE_PA + 0x2AE0U)

/* Persistent 128-slot TileCache metadata + upper 64 tiles in zero-wait TCSM0 */
#define TCACHE_TAGS        (TCSM0_PTR->tcache_tags)
#define TCACHE_BLANK       (TCSM0_PTR->tcache_blank)
#define TCACHE_HI_VA       ((uint8_t *)(TCSM0_PTR->tcache_hi))

#define SUB_SCREEN_DEPTH  0U
#define MAIN_SCREEN_DEPTH 32U
#define H_FLIP            0x4000U
#define V_FLIP            0x8000U

#define CM_NONE           0
#define CM_ADD            1
#define CM_ADD1_2         2
#define CM_SUB            3
#define CM_SUB1_2         4
#define CM_FIXED_ADD1_2   5
#define CM_FIXED_SUB1_2   6

/* Packed unaligned 32-bit accessors (MIPS32 lwl/lwr & swl/swr) */
struct __attribute__((packed)) aux_u32_ua { uint32_t v; };
static inline uint32_t load_u32_ua(const void *p) { return ((const struct aux_u32_ua *)p)->v; }
static inline void store_u32_ua(void *p, uint32_t v) { ((struct aux_u32_ua *)p)->v = v; }

/* Exact RGB565 Color Math matching PocketSNES+ gfx.h & tile_mxu.h bit-for-bit */
__attribute__((noinline))
static uint16_t color_add(uint16_t c1, uint16_t c2)
{
	uint32_t x = (((c1 & 0xF7DEu) + (c2 & 0xF7DEu)) >> 1) + (c1 & c2 & 0x0821u);
	uint32_t ov = x & 0x8410u;
	uint32_t sat = ((ov << 1) - (ov >> 4)) | ((ov & 0x0400u) >> 5);
	return (uint16_t)((((x & ~ov) << 1) | sat) | ((c1 ^ c2) & 0x0821u));
}

__attribute__((noinline))
static uint16_t color_add1_2(uint16_t c1, uint16_t c2)
{
	return (uint16_t)((((c1 & 0xF7DEu) + (c2 & 0xF7DEu)) >> 1) + (c1 & c2 & 0x0821u));
}

__attribute__((noinline))
static uint16_t color_sub(uint16_t c1, uint16_t c2)
{
	uint32_t x = (((uint32_t)c1 | 0x10820u) - ((uint32_t)c2 & 0xF7DEu)) >> 1;
	uint32_t hi = x & 0x8410u;
	uint32_t mask = ((hi << 1) - (hi >> 4)) | ((hi & 0x0400u) >> 5);
	uint32_t v = (((x & mask) & ~hi) << 1) & 0xFFFFu;
	if ((v & 0xF800u) == 0) v |= 0x0800u;
	if ((v & 0x07E0u) == 0) v |= 0x0020u;
	if ((v & 0x001Fu) == 0) v |= 0x0001u;
	return (uint16_t)(v + (c1 & 0x0821u) - (c2 & 0x0821u));
}

__attribute__((noinline))
static uint16_t color_sub1_2(uint16_t c1, uint16_t c2)
{
	uint32_t x = (((uint32_t)c1 | 0x10820u) - ((uint32_t)c2 & 0xF7DEu)) >> 1;
	uint32_t hi = x & 0x8410u;
	uint32_t mask = ((hi << 1) - (hi >> 4)) | ((hi & 0x0400u) >> 5);
	return (uint16_t)((x & mask) & ~hi);
}

__attribute__((noinline))
static uint32_t color_add_2px(uint32_t p1, uint32_t p2)
{
	uint32_t x   = ((p1 & 0xF7DEF7DEu) >> 1) + ((p2 & 0xF7DEF7DEu) >> 1) + (p1 & p2 & 0x08210821u);
	uint32_t ov  = x & 0x84108410u;
	uint32_t ov4 = ov >> 4;
	uint32_t sat = ((ov - ov4) << 1) | ov4 | ((ov & 0x04000400u) >> 5);
	return (((x & ~ov) << 1) | sat) | ((p1 ^ p2) & 0x08210821u);
}

static inline uint32_t color_add1_2_2px(uint32_t p1, uint32_t p2)
{
	return ((p1 & 0xF7DEF7DEu) >> 1) + ((p2 & 0xF7DEF7DEu) >> 1) + (p1 & p2 & 0x08210821u);
}

static inline void store_4px(uint16_t *dst, uint32_t p01, uint32_t p23)
{
	dst[0] = (uint16_t)p01;
	dst[1] = (uint16_t)(p01 >> 16);
	dst[2] = (uint16_t)p23;
	dst[3] = (uint16_t)(p23 >> 16);
}

static inline void sub_4px_mem(uint16_t *dst, const uint16_t *sub, uint32_t p01, uint32_t p23)
{
#ifdef SNES_PPU_AUX_HOST_TEST
	uint16_t ps[4] = { (uint16_t)p01, (uint16_t)(p01 >> 16), (uint16_t)p23, (uint16_t)(p23 >> 16) };
	for (int i = 0; i < 4; i++) {
		int r = (int)(ps[i] & 0xF800u) - (int)(sub[i] & 0xF800u); if (r < 0) r = 0;
		int g = (int)(ps[i] & 0x07E0u) - (int)(sub[i] & 0x07E0u); if (g < 0) g = 0;
		int b = (int)(ps[i] & 0x001Fu) - (int)(sub[i] & 0x001Fu); if (b < 0) b = 0;
		dst[i] = (uint16_t)(r | g | b);
	}
#else
	snes_sub_4px_mem_mxu(dst, sub, p01, p23);
#endif
}

static inline void sub_4px_fixed(uint16_t *dst, uint32_t fixed2, uint32_t p01, uint32_t p23)
{
	uint32_t sf[2] = { fixed2, fixed2 };
	sub_4px_mem(dst, (const uint16_t *)sf, p01, p23);
}

static inline void sub1_2_4px_mem(uint16_t *dst, const uint16_t *sub, uint32_t p01, uint32_t p23)
{
#ifdef SNES_PPU_AUX_HOST_TEST
	uint16_t ps[4] = { (uint16_t)p01, (uint16_t)(p01 >> 16), (uint16_t)p23, (uint16_t)(p23 >> 16) };
	for (int i = 0; i < 4; i++) {
		int r = (int)(ps[i] & 0xF800u) - (int)(sub[i] & 0xF800u); if (r < 0) r = 0;
		int g = (int)(ps[i] & 0x07E0u) - (int)(sub[i] & 0x07E0u); if (g < 0) g = 0;
		int b = (int)(ps[i] & 0x001Fu) - (int)(sub[i] & 0x001Fu); if (b < 0) b = 0;
		dst[i] = (uint16_t)(((r >> 1) & 0xF800u) | ((g >> 1) & 0x07E0u) | ((b >> 1) & 0x001Fu));
	}
#else
	snes_sub1_2_4px_mem_mxu(dst, sub, p01, p23);
#endif
}

static inline void sub1_2_4px_fixed(uint16_t *dst, uint32_t fixed2, uint32_t p01, uint32_t p23)
{
	uint32_t sf[2] = { fixed2, fixed2 };
	sub1_2_4px_mem(dst, (const uint16_t *)sf, p01, p23);
}

__attribute__((noinline))
static uint16_t apply_cm_px(int mode, uint16_t col, uint8_t sd, uint16_t sub_col, uint16_t fixed_col)
{
	switch (mode) {
	case CM_ADD:
		return sd ? color_add(col, (sd == 1) ? fixed_col : sub_col) : col;
	case CM_ADD1_2:
		if (sd == 1) return color_add(col, fixed_col);
		return sd ? color_add1_2(col, sub_col) : col;
	case CM_SUB:
		return sd ? color_sub(col, (sd == 1) ? fixed_col : sub_col) : col;
	case CM_SUB1_2:
		if (sd == 1) return color_sub(col, fixed_col);
		return sd ? color_sub1_2(col, sub_col) : col;
	case CM_FIXED_ADD1_2:
		return (sd == 1) ? color_add1_2(col, fixed_col) : col;
	case CM_FIXED_SUB1_2:
		return (sd == 1) ? color_sub1_2(col, fixed_col) : col;
	default:
		return col;
	}
}

/* 64-byte compact bitplane expansion LUT (LSB_FIRST, exact match to odd_high/even_high) */
static const uint32_t bp_lut[16] = {
	0x00000000U, 0x01000000U, 0x00010000U, 0x01010000U,
	0x00000100U, 0x01000100U, 0x00010100U, 0x01010100U,
	0x00000001U, 0x01000001U, 0x00010001U, 0x01010001U,
	0x00000101U, 0x01000101U, 0x00010101U, 0x01010101U
};

struct ppu_ctx {
	struct aux_snes_hybrid_sram *sram;
	struct aux_snes_ppu_job *job;
	struct aux_snes_ppu_band *band;
	uint32_t strip_y0;
	uint32_t strip_h;
	uint32_t y_step;
	uint32_t y_parity;

	/* Active pass targets */
	uint16_t *cur_screen;
	uint8_t  *cur_zbuf;
	const struct aux_snes_clip *cur_clip;
	int       cm_mode;
	uint8_t   z1;
	uint8_t   z2;

	/* Active layer BG state */
	uint32_t bit_shift;    /* 2, 4, or 8 */
	uint32_t tile_shift;   /* 4, 5, or 6 */
	uint32_t tile_addr;
	uint32_t name_select;
	uint32_t start_pal;
	uint32_t pal_shift;
	uint32_t pal_mask;
	uint8_t  direct_col;
	int8_t   dc_loaded;    /* 0..7 = loaded DirectColourMaps row, -1 = none */

	/* Active tilemap cache */
	uint32_t tmap_off0;
	uint32_t tmap_off1;

	/* Telemetry */
	uint32_t tiles_drawn;
	uint32_t tile_miss;
	uint32_t m7_miss;
};

__attribute__((noinline))
static void fill_u32(void *dst, uint32_t val, uint32_t words)
{
	uint32_t *p = (uint32_t *)dst;
	while (words--)
		*p++ = val;
}

__attribute__((noinline))
static void copy_u32(void *dst, const void *src, uint32_t words)
{
	uint32_t *d = (uint32_t *)dst;
	const uint32_t *s = (const uint32_t *)src;
	while (words--)
		*d++ = *s++;
}

__attribute__((noinline))
static void fill_bytes(uint8_t *dst, uint8_t val, uint32_t n)
{
	while (n--)
		*dst++ = val;
}

__attribute__((noinline))
static const uint16_t *get_direct_col_map(struct ppu_ctx *c, uint32_t pal)
{
	pal &= 7U;
	if ((int8_t)pal != c->dc_loaded) {
		uint32_t src = c->job->meta_phys
		             + (uint32_t)offsetof(struct aux_snes_ppu_meta, direct_color_maps)
		             + (pal << 9);
		gp1_xfer(src, ARENA_DCMAP_PA, 512U, 512U, 512U, 512U);
		c->dc_loaded = (int8_t)pal;
	}
	return ARENA_DCMAP_VA;
}

/* ============================================================================
 * 128-Slot Persistent Zero-Wait Decoded Tile Cache (64 TCSM1 + 64 TCSM0)
 * ============================================================================ */

static inline uint8_t *tcache_slot_ptr(uint32_t slot)
{
	return (slot < 64U) ? (ARENA_TCACHE_VA + (slot << 6))
	                    : (TCACHE_HI_VA + ((slot - 64U) << 6));
}

__attribute__((noinline))
static const uint8_t *tcache_decode_miss(struct ppu_ctx *c, uint32_t tile_addr,
                                         uint32_t bit_shift, uint32_t key, uint32_t slot)
{
	uint32_t raw_bytes = (bit_shift == 4U) ? 32U : ((bit_shift == 2U) ? 16U : 64U);
	gp1_xfer(c->job->vram_phys + tile_addr, ARENA_RAW_PA, raw_bytes, raw_bytes, raw_bytes, raw_bytes);

	const uint8_t *tp = ARENA_RAW_VA;
	uint8_t *slot_ptr = tcache_slot_ptr(slot);
	uint32_t *dst = (uint32_t *)slot_ptr;
	uint32_t non_zero = 0;

	/* Specialized branchless 4bpp vs 2/8bpp decoder */
	for (int line = 0; line < 8; line++, tp += 2) {
		uint32_t p1 = bp_lut[tp[0] >> 4] | (bp_lut[tp[1] >> 4] << 1);
		uint32_t p2 = bp_lut[tp[0] & 15] | (bp_lut[tp[1] & 15] << 1);
		if (bit_shift >= 4U) {
			p1 |= (bp_lut[tp[16] >> 4] << 2) | (bp_lut[tp[17] >> 4] << 3);
			p2 |= (bp_lut[tp[16] & 15] << 2) | (bp_lut[tp[17] & 15] << 3);
			if (bit_shift == 8U) {
				p1 |= (bp_lut[tp[32] >> 4] << 4) | (bp_lut[tp[33] >> 4] << 5)
				    | (bp_lut[tp[48] >> 4] << 6) | (bp_lut[tp[49] >> 4] << 7);
				p2 |= (bp_lut[tp[32] & 15] << 4) | (bp_lut[tp[33] & 15] << 5)
				    | (bp_lut[tp[48] & 15] << 6) | (bp_lut[tp[49] & 15] << 7);
			}
		}
		*dst++ = p1;
		*dst++ = p2;
		non_zero |= p1 | p2;
	}

	/* If a 128B Mode 7 block occupied the even/odd pair in TCSM1 (slots 0..63), invalidate its tag */
	if (slot < 64U && (TCACHE_TAGS[slot & ~1U] & 0x80000000U))
		TCACHE_TAGS[slot & ~1U] = 0xFFFFFFFFU;
	TCACHE_TAGS[slot] = key;
	TCACHE_BLANK[slot] = non_zero ? 0U : 1U;
	c->tile_miss++;
	return non_zero ? slot_ptr : NULL;
}

static inline const uint8_t *tcache_get(struct ppu_ctx *c, uint32_t tile_addr)
{
	uint32_t bs = c->bit_shift;
	uint32_t key = (bs << 16) | tile_addr;
	uint32_t slot = ((tile_addr >> c->tile_shift) ^ (bs << 5)) & 127U;
	if (TCACHE_TAGS[slot] == key)
		return TCACHE_BLANK[slot] ? NULL : tcache_slot_ptr(slot);
	return tcache_decode_miss(c, tile_addr, bs, key, slot);
}

/* ============================================================================
 * Fast Inlined 4-Pixel Tile Writers (Normal & Color-Math, Unflipped & H-Flipped)
 * ============================================================================ */

static inline uint32_t bswap32(uint32_t v)
{
	return ((v & 0x000000FFu) << 24) | ((v & 0x0000FF00u) << 8)
	     | ((v & 0x00FF0000u) >> 8)  | ((v & 0xFF000000u) >> 24);
}

__attribute__((noinline))
static void write_4px_normal_slow(uint16_t *scr, uint8_t *zbuf, uint32_t pix4,
                                  const uint16_t *pal, uint8_t z1, uint8_t z2, uint32_t z4)
{
	for (int i = 0; i < 4; i++, pix4 >>= 8, z4 >>= 8) {
		uint32_t p = pix4 & 0xffu;
		if (z1 > (z4 & 0xffu) && p) { scr[i] = pal[p]; zbuf[i] = z2; }
	}
}

static inline __attribute__((always_inline)) void write_4px_normal(
	uint16_t *scr, uint8_t *zbuf, uint32_t pix4,
	const uint16_t *pal, uint8_t z1, uint8_t z2,
	uint32_t z1_4, uint32_t z1_m1_4, uint32_t z2_4)
{
	uint32_t z4 = load_u32_ua(zbuf);
	if (((z4 - z1_4) & 0x80808080u) == 0)
		return;

	if (((z1_m1_4 - z4) & 0x80808080u) == 0 &&
	    (((pix4 - 0x01010101u) & ~pix4 & 0x80808080u) == 0)) {
		uint16_t c0 = pal[pix4 & 0xffu];
		uint16_t c1 = pal[(pix4 >> 8) & 0xffu];
		uint16_t c2 = pal[(pix4 >> 16) & 0xffu];
		uint16_t c3 = pal[pix4 >> 24];
		store_u32_ua(zbuf, z2_4);
		scr[0] = c0; scr[1] = c1; scr[2] = c2; scr[3] = c3;
		return;
	}

	write_4px_normal_slow(scr, zbuf, pix4, pal, z1, z2, z4);
}

__attribute__((noinline))
static void write_4px_cm(uint16_t *scr, const uint16_t *sub, uint8_t *zbuf, const uint8_t *subz,
                         uint32_t pix4, const uint16_t *pal, uint8_t z1, uint8_t z2,
                         uint32_t z1_4, uint32_t z1_m1_4, uint32_t z2_4,
                         int mode, uint16_t fixed_col, uint32_t fixed2)
{
	uint32_t z4 = load_u32_ua(zbuf);
	if (((z4 - z1_4) & 0x80808080u) == 0)
		return;

	if (((z1_m1_4 - z4) & 0x80808080u) == 0) {
		if (((pix4 - 0x01010101u) & ~pix4 & 0x80808080u) == 0) {
			uint32_t c0 = pal[pix4 & 0xffu];
			uint32_t c1 = pal[(pix4 >> 8) & 0xffu];
			uint32_t c2 = pal[(pix4 >> 16) & 0xffu];
			uint32_t c3 = pal[pix4 >> 24];
			uint32_t p01 = c0 | (c1 << 16);
			uint32_t p23 = c2 | (c3 << 16);
			store_u32_ua(zbuf, z2_4);

			uint32_t sd4 = load_u32_ua(subz);
			if (mode == CM_FIXED_ADD1_2 || mode == CM_FIXED_SUB1_2) {
				if (sd4 == 0x01010101u) {
					if (mode == CM_FIXED_ADD1_2)
						store_4px(scr, color_add1_2_2px(p01, fixed2), color_add1_2_2px(p23, fixed2));
					else
						sub1_2_4px_fixed(scr, fixed2, p01, p23);
					return;
				}
				uint32_t x1 = sd4 ^ 0x01010101u;
				if (((x1 - 0x01010101u) & ~x1 & 0x80808080u) == 0) {
					store_4px(scr, p01, p23);
					return;
				}
			} else {
				if (sd4 == 0u) {
					store_4px(scr, p01, p23);
					return;
				}
				if (sd4 == 0x01010101u) {
					if (mode == CM_ADD || mode == CM_ADD1_2)
						store_4px(scr, color_add_2px(p01, fixed2), color_add_2px(p23, fixed2));
					else
						sub_4px_fixed(scr, fixed2, p01, p23);
					return;
				}
				if (((sd4 - 0x02020202u) & 0x80808080u) == 0) {
					if (mode == CM_ADD) {
						store_4px(scr, color_add_2px(p01, load_u32_ua(sub)),
						               color_add_2px(p23, load_u32_ua(sub + 2)));
					} else if (mode == CM_ADD1_2) {
						store_4px(scr, color_add1_2_2px(p01, load_u32_ua(sub)),
						               color_add1_2_2px(p23, load_u32_ua(sub + 2)));
					} else if (mode == CM_SUB) {
						sub_4px_mem(scr, sub, p01, p23);
					} else {
						sub1_2_4px_mem(scr, sub, p01, p23);
					}
					return;
				}
			}
			scr[0] = apply_cm_px(mode, (uint16_t)c0, (uint8_t)(sd4 & 0xffu),         sub[0], fixed_col);
			scr[1] = apply_cm_px(mode, (uint16_t)c1, (uint8_t)((sd4 >> 8) & 0xffu),  sub[1], fixed_col);
			scr[2] = apply_cm_px(mode, (uint16_t)c2, (uint8_t)((sd4 >> 16) & 0xffu), sub[2], fixed_col);
			scr[3] = apply_cm_px(mode, (uint16_t)c3, (uint8_t)(sd4 >> 24),           sub[3], fixed_col);
			return;
		}
		for (int i = 0; i < 4; i++, pix4 >>= 8) {
			uint32_t p = pix4 & 0xffu;
			if (p) { scr[i] = apply_cm_px(mode, pal[p], subz[i], sub[i], fixed_col); zbuf[i] = z2; }
		}
		return;
	}

	for (int i = 0; i < 4; i++, pix4 >>= 8, z4 >>= 8) {
		uint32_t p = pix4 & 0xffu;
		if (z1 > (z4 & 0xffu) && p) { scr[i] = apply_cm_px(mode, pal[p], subz[i], sub[i], fixed_col); zbuf[i] = z2; }
	}
}

static void draw_tile(struct ppu_ctx *c, uint32_t tile, int32_t offset,
                      uint32_t start_line, uint32_t line_count,
                      uint32_t mask1, uint32_t mask2, int clipped)
{
	uint32_t taddr = c->tile_addr + ((tile & 0x3FFu) << c->tile_shift);
	if ((tile & 0x1FFu) >= 256u)
		taddr += c->name_select;
	taddr &= 0xFFFFu;

	const uint8_t *pCache = tcache_get(c, taddr);
	if (!pCache)
		return;

	c->tiles_drawn++;
	const uint16_t *pal;
	if (c->direct_col) {
		pal = get_direct_col_map(c, (tile >> 10) & c->pal_mask);
	} else {
		pal = &c->sram->screen_colors[(((tile >> 10) & c->pal_mask) << c->pal_shift) + c->start_pal];
	}

	int hflip = (tile & H_FLIP) ? 1 : 0;
	int tile_step = (c->y_step == 2U) ? 16 : 8;
	int row_step = (tile & V_FLIP) ? -tile_step : tile_step;
	uint32_t ppl_step = (c->y_step == 2U) ? 512U : 256U;

	const uint8_t *bp = (tile & V_FLIP) ? (pCache + 56U - start_line) : (pCache + start_line);
	uint16_t *scr  = c->cur_screen + offset;
	uint8_t  *zbuf = c->cur_zbuf + offset;

	uint8_t  z1 = c->z1, z2 = c->z2;
	uint32_t z1_4    = (uint32_t)z1 * 0x01010101u;
	uint32_t z1_m1_4 = (uint32_t)(z1 - 1u) * 0x01010101u;
	uint32_t z2_4    = (uint32_t)z2 * 0x01010101u;

	int mode = c->cm_mode;
	if (mode == CM_NONE) {
		/* Ultra-hot zero-call normal tile path! */
		for (uint32_t l = line_count; l != 0; l--, bp += row_step, scr += ppl_step, zbuf += ppl_step) {
			uint32_t w0, w1;
			if (!hflip) {
				w0 = *(const uint32_t *)bp;
				w1 = *(const uint32_t *)(bp + 4);
			} else {
				w0 = *(const uint32_t *)(bp + 4);
				w1 = *(const uint32_t *)bp;
				if (w0) w0 = bswap32(w0);
				if (w1) w1 = bswap32(w1);
			}
			if (clipped) { w0 &= mask1; w1 &= mask2; }
			if (w0) write_4px_normal(scr,     zbuf,     w0, pal, z1, z2, z1_4, z1_m1_4, z2_4);
			if (w1) write_4px_normal(scr + 4, zbuf + 4, w1, pal, z1, z2, z1_4, z1_m1_4, z2_4);
		}
		return;
	}

	const uint16_t *sub  = ARENA_SUBSCR_VA + offset;
	const uint8_t  *subz = ARENA_SUBZ_VA + offset;
	uint16_t fcol = c->band->fixed_colour;
	uint32_t f2   = (uint32_t)fcol | ((uint32_t)fcol << 16);

	for (uint32_t l = line_count; l != 0; l--, bp += row_step, scr += ppl_step, sub += ppl_step, zbuf += ppl_step, subz += ppl_step) {
		uint32_t w0 = *(const uint32_t *)(hflip ? (bp + 4) : bp);
		uint32_t w1 = *(const uint32_t *)(hflip ? bp : (bp + 4));
		if (hflip) {
			if (w0) w0 = bswap32(w0);
			if (w1) w1 = bswap32(w1);
		}
		if (clipped) { w0 &= mask1; w1 &= mask2; }
		if (w0) write_4px_cm(scr,     sub,     zbuf,     subz,     w0, pal, z1, z2, z1_4, z1_m1_4, z2_4, mode, fcol, f2);
		if (w1) write_4px_cm(scr + 4, sub + 4, zbuf + 4, subz + 4, w1, pal, z1, z2, z1_4, z1_m1_4, z2_4, mode, fcol, f2);
	}
}

__attribute__((noinline))
static void draw_clipped_tile(struct ppu_ctx *c, uint32_t tile, int32_t offset,
                              uint32_t start_px, uint32_t width,
                              uint32_t start_line, uint32_t line_count)
{
	uint32_t d1 = (start_px >= 4u) ? 0x00000000u : 0xFFFFFFFFu;
	uint32_t d2 = (start_px + width <= 4u) ? 0x00000000u : 0xFFFFFFFFu;

	if (start_px > 4u)
		d2 = 0xFFFFFFFFu << ((start_px - 4u) * 8u);
	else if (start_px > 0u && start_px < 4u)
		d1 = 0xFFFFFFFFu << (start_px * 8u);

	if (start_px + width < 4u)
		d1 &= (1u << ((start_px + width) * 8u)) - 1u;
	else if (start_px + width > 4u && start_px + width < 8u)
		d2 &= (1u << ((start_px + width - 4u) * 8u)) - 1u;

	draw_tile(c, tile, offset, start_line, line_count, d1, d2, 1);
}

__attribute__((noinline))
static void select_cm(struct ppu_ctx *c, int normal)
{
	if (normal) {
		c->cm_mode = CM_NONE;
		return;
	}
	uint8_t r2131 = c->band->r2131;
	uint8_t r2130 = c->band->r2130;
	switch (r2131 & 0xC0u) {
	case 0x00u: c->cm_mode = CM_ADD; break;
	case 0x40u: c->cm_mode = (r2130 & 2u) ? CM_ADD1_2 : CM_FIXED_ADD1_2; break;
	case 0x80u: c->cm_mode = CM_SUB; break;
	default:    c->cm_mode = (r2130 & 2u) ? CM_SUB1_2 : CM_FIXED_SUB1_2; break;
	}
}

/* ============================================================================
 * OBJs (Sprites) for Current 4-Line Strip
 * ============================================================================ */

static void draw_objs_strip(struct ppu_ctx *c, int on_main, uint8_t D)
{
	c->bit_shift   = 4U;
	c->tile_shift  = 5U;
	c->tile_addr   = c->band->obj_name_base;
	c->start_pal   = 128U;
	c->pal_shift   = 4U;
	c->pal_mask    = 7U;
	c->name_select = c->band->obj_name_select;
	c->direct_col  = 0U;

	struct { uint16_t pos; uint8_t val; } wins[8];
	uint32_t clipcount = c->cur_clip->count[4];
	if (!clipcount) {
		wins[0].pos = 0;    wins[0].val = 1;
		wins[1].pos = 256;  wins[1].val = 0;
		wins[2].pos = 1000; wins[2].val = 0;
	} else {
		wins[0].pos = 1000; wins[0].val = 0;
		uint32_t n = 1;
		for (uint32_t clip = 0; clip < clipcount; clip++) {
			uint16_t l = c->cur_clip->left[clip][4];
			uint16_t r = c->cur_clip->right[clip][4];
			if (r <= l) continue;
			uint32_t j = 0;
			while (j < n && wins[j].pos < l) j++;
			if (j < n && wins[j].pos == l) {
				wins[j].val = 1;
			} else {
				for (uint32_t k = n; k > j; k--) wins[k] = wins[k - 1];
				wins[j].pos = l; wins[j].val = 1; n++;
			}
			j = 0;
			while (j < n && wins[j].pos < r) j++;
			if (j >= n || wins[j].pos != r) {
				for (uint32_t k = n; k > j; k--) wins[k] = wins[k - 1];
				wins[j].pos = r; wins[j].val = 0; n++;
			}
		}
	}

	int sub_or_add4 = (c->band->r2131 & (1U << 4)) ? 1 : 0;
	int pseudo = (c->band->flags & AUX_PPU_FLAG_PSEUDO) ? 1 : 0;
	c->z1 = (uint8_t)(D + 2U);

	for (uint32_t r = 0; r < c->strip_h; r++) {
		uint32_t Y = c->strip_y0 + r;
		if (c->y_step == 2U && ((Y & 1U) != c->y_parity))
			continue;

		const struct aux_snes_obj_line *ol = &ARENA_OBJLN_VA[r];
		int32_t offset = (int32_t)(r << 8);
		int tiles = ol->tiles;

		for (int i = 0; i < 32; i++) {
			int S = ol->obj[i].sprite;
			if (S < 0) break;
			const struct aux_snes_obj_info *oi = &c->sram->obj_info[S];
			tiles += oi->visible_tiles;
			if (tiles <= 0) continue;

			if (on_main && sub_or_add4)
				select_cm(c, (!pseudo && oi->palette < 4U));

			uint32_t obj_line = ol->obj[i].line;
			uint32_t base_tile = ((((obj_line << 1) + (oi->name & 0xF0U)) & 0xF0U)
			                    | (oi->name & 0x100U)
			                    | ((uint32_t)oi->palette << 10));
			int tile_x = oi->name & 0x0F;
			uint32_t tile_line = (obj_line & 7U) << 3;
			int tile_inc = 1;
			int obj_w = oi->width_hflip & 0x7F;

			if (oi->width_hflip & 0x80U) {
				tile_x = (tile_x + (obj_w >> 3) - 1) & 0x0F;
				base_tile |= H_FLIP;
				tile_inc = -1;
			}

			c->z2 = (uint8_t)((oi->priority + 1U) * 4U + D);

			int win_stat = 1;
			int win_idx = 0;
			int next_pos = -1000;
			int X = oi->hpos;
			int end_x = X + obj_w;
			for (int t = tiles, O = offset + X; X <= 256 && X < end_x;
			     tile_x = (tile_x + tile_inc) & 0x0F, X += 8, O += 8) {
				if (X < -7 || --t < 0 || X == 256) continue;
				if (X >= next_pos) {
					while (win_idx < 7 && wins[win_idx].pos <= X) win_idx++;
					win_stat = (win_idx == 0) ? 0 : wins[win_idx - 1].val;
					next_pos = (win_idx < 7) ? wins[win_idx].pos : 1000;
				}
				if (X + 8 < next_pos) {
					if (win_stat)
						draw_tile(c, base_tile | (uint32_t)tile_x, O, tile_line, 1U, 0, 0, 0);
				} else {
					int x = X;
					while (x < X + 8) {
						if (win_stat)
							draw_clipped_tile(c, base_tile | (uint32_t)tile_x, O,
							                  (uint32_t)(x - X), (uint32_t)(next_pos - x), tile_line, 1U);
						x = next_pos;
						while (win_idx < 7 && wins[win_idx].pos <= x) win_idx++;
						win_stat = (win_idx == 0) ? 0 : wins[win_idx - 1].val;
						next_pos = (win_idx < 7) ? wins[win_idx].pos : 1000;
						if (next_pos > X + 8) next_pos = X + 8;
					}
				}
			}
		}
	}
}

/* ============================================================================
 * Standard Tilemap BG (Modes 0, 1, 3) for Current 4-Line Strip
 * ============================================================================ */

static const uint8_t bg_bit_shifts[4][4]  = { {2,2,2,2}, {4,4,2,0}, {4,4,0,0}, {8,4,0,0} };
static const uint8_t bg_tile_shifts[4][4] = { {4,4,4,4}, {5,5,4,0}, {5,5,0,0}, {6,5,0,0} };
static const uint8_t bg_pal_shifts[4][4]  = { {2,2,2,2}, {4,4,2,0}, {4,4,0,0}, {0,4,0,0} };
static const uint8_t bg_pal_masks[4][4]   = { {7,7,7,7}, {7,7,7,0}, {7,7,0,0}, {0,7,0,0} };

__attribute__((noinline))
static void fetch_tmap_rows(struct ppu_ctx *c, uint32_t off0, uint32_t off1)
{
	if (c->tmap_off0 != off0) {
		gp1_xfer(c->job->vram_phys + off0, ARENA_TMAP_PA, 64U, 64U, 64U, 64U);
		c->tmap_off0 = off0;
	}
	if (off1 != off0) {
		if (c->tmap_off1 != off1) {
			gp1_xfer(c->job->vram_phys + off1, ARENA_TMAP_PA + 64U, 64U, 64U, 64U, 64U);
			c->tmap_off1 = off1;
		}
	}
}

static inline uint32_t bg_tile_sub(uint32_t tile, uint32_t tile_size, uint32_t t1, uint32_t t2, uint32_t quot)
{
	if (tile_size == 8U)
		return tile;
	if (tile & H_FLIP)
		return tile + ((tile & V_FLIP) ? t2 : t1) + 1U - (quot & 1U);
	return tile + ((tile & V_FLIP) ? t2 : t1) + (quot & 1U);
}

static void draw_bg_strip(struct ppu_ctx *c, uint32_t bg_mode, uint32_t bg, uint8_t z_lo, uint8_t z_hi)
{
	const struct aux_snes_bg_cfg *cfg = &c->band->bg[bg];
	uint32_t tile_size = cfg->bg_size ? 16U : 8U;

	c->bit_shift   = bg_bit_shifts[bg_mode][bg];
	c->tile_shift  = bg_tile_shifts[bg_mode][bg];
	c->tile_addr   = ((uint32_t)cfg->name_base << 1) & 0xFFFFU;
	c->name_select = 0U;
	c->pal_shift   = bg_pal_shifts[bg_mode][bg];
	c->pal_mask    = bg_pal_masks[bg_mode][bg];
	c->start_pal   = (bg_mode == 0U) ? (bg << 5) : 0U;
	c->direct_col  = (bg_mode == 3U && bg == 0U && (c->band->r2130 & 1U)) ? 1U : 0U;

	uint32_t sc0 = ((uint32_t)cfg->sc_base << 1) & 0xFFFFU;
	uint32_t sc1 = (cfg->sc_size & 1U) ? ((sc0 + 2048U) & 0xFFFFU) : sc0;
	uint32_t sc2 = (cfg->sc_size & 2U) ? ((sc1 + 2048U) & 0xFFFFU) : sc0;
	uint32_t sc3 = (cfg->sc_size & 1U) ? ((sc2 + 2048U) & 0xFFFFU) : sc2;

	uint32_t offset_mask  = (tile_size == 16U) ? 0x3FFU : 0x1FFU;
	uint32_t offset_shift = (tile_size == 16U) ? 4U : 3U;
	uint8_t depths[2] = { z_lo, z_hi };

	uint32_t step_lines;
	for (uint32_t r = 0; r < c->strip_h; r += step_lines) {
		uint32_t Y = c->strip_y0 + r;
		uint32_t voff = ARENA_LDATA_VA[r].bg[bg].voffset;
		uint32_t hoff = ARENA_LDATA_VA[r].bg[bg].hoffset;
		uint32_t virt_align = (Y + voff) & 7U;

		uint32_t lines = 1U;
		while (lines < (8U - virt_align) && (r + lines) < c->strip_h) {
			if (voff != ARENA_LDATA_VA[r + lines].bg[bg].voffset ||
			    hoff != ARENA_LDATA_VA[r + lines].bg[bg].hoffset)
				break;
			lines++;
		}
		step_lines = lines;

		uint32_t draw_r = r;
		if (c->y_step == 2U) {
			if (((Y & 1U) != c->y_parity)) {
				draw_r++;
				virt_align++;
				lines--;
				if (lines == 0U)
					continue;
			}
			lines = (lines + 1U) >> 1;
		}
		virt_align <<= 3;

		uint32_t screen_line = (voff + Y) >> offset_shift;
		uint32_t t1 = (((voff + Y) & 15U) > 7U) ? 16U : 0U;
		uint32_t t2 = 16U - t1;

		uint32_t row_off = (screen_line & 0x1FU) << 6;
		uint32_t b1_off = (((screen_line & 0x20U) ? sc2 : sc0) + row_off) & 0xFFFFU;
		uint32_t b2_off = (((screen_line & 0x20U) ? sc3 : sc1) + row_off) & 0xFFFFU;

		fetch_tmap_rows(c, b1_off, b2_off);
		const uint16_t *b1 = ARENA_TMAP_VA;
		const uint16_t *b2 = (b2_off == b1_off) ? ARENA_TMAP_VA : (ARENA_TMAP_VA + 32);

		uint32_t clipcount = c->cur_clip->count[bg];
		if (!clipcount) clipcount = 1U;

		for (uint32_t clip = 0; clip < clipcount; clip++) {
			uint32_t left = 0U, right = 256U;
			if (c->cur_clip->count[bg]) {
				left  = c->cur_clip->left[clip][bg];
				right = c->cur_clip->right[clip][bg];
				if (right <= left) continue;
			}

			int32_t s = (int32_t)((draw_r << 8) + left);
			uint32_t hpos = (hoff + left) & offset_mask;
			uint32_t quot = hpos >> 3;
			uint32_t count = 0U;
			const uint16_t *t = (tile_size == 8U)
				? ((quot > 31U) ? (b2 + (quot & 0x1FU)) : (b1 + quot))
				: ((quot > 63U) ? (b2 + ((quot >> 1) & 0x1FU)) : (b1 + (quot >> 1)));

			uint32_t width = right - left;

			/* Left edge clipped tile */
			if (hpos & 7U) {
				uint32_t off = hpos & 7U;
				count = 8U - off;
				if (count > width) count = width;
				s -= (int32_t)off;
				uint32_t tile = *t;
				c->z1 = c->z2 = depths[(tile & 0x2000U) >> 13];
				draw_clipped_tile(c, bg_tile_sub(tile, tile_size, t1, t2, quot), s, off, count, virt_align, lines);
				if (tile_size == 8U) {
					t++;
					if (quot == 31U) t = b2; else if (quot == 63U) t = b1;
				} else {
					t += (quot & 1U);
					if (quot == 63U) t = b2; else if (quot == 127U) t = b1;
				}
				quot++;
				s += 8;
			}

			/* Middle unclipped tiles */
			count = width - count;
			uint32_t middle = count >> 3;
			count &= 7U;
			for (uint32_t m = middle; m > 0U; m--, s += 8, quot++) {
				uint32_t tile = *t;
				c->z1 = c->z2 = depths[(tile & 0x2000U) >> 13];
				draw_tile(c, bg_tile_sub(tile, tile_size, t1, t2, quot), s, virt_align, lines, 0, 0, 0);
				if (tile_size == 8U) {
					t++;
					if (quot == 31U) t = b2; else if (quot == 63U) t = b1;
				} else {
					t += (quot & 1U);
					if (quot == 63U) t = b2; else if (quot == 127U) t = b1;
				}
			}

			/* Right edge clipped tile */
			if (count) {
				uint32_t tile = *t;
				c->z1 = c->z2 = depths[(tile & 0x2000U) >> 13];
				draw_clipped_tile(c, bg_tile_sub(tile, tile_size, t1, t2, quot), s, 0U, count, virt_align, lines);
			}
		}
	}
}

/* ============================================================================
 * Mode 7 Background (32-Slot x 128B Persistent VRAM Block Cache in TCSM1)
 * ============================================================================ */

#define CLIP_10_BIT_SIGNED(a) \
	(((a) & ((1 << 10) - 1)) + (((((a) & (1 << 13)) ^ (1 << 13)) - (1 << 13)) >> 3))

__attribute__((noinline))
static const uint8_t *m7_vram_miss(struct ppu_ctx *c, uint32_t blk, uint32_t slot)
{
	uint32_t src = c->job->vram_phys + (blk << 7);
	uint32_t dst = ARENA_TCACHE_PA + (slot << 7);
	gp1_xfer(src, dst, 128U, 128U, 128U, 128U);
	TCACHE_TAGS[slot << 1] = 0x80000000U | blk;
	TCACHE_TAGS[(slot << 1) + 1U] = 0xFFFFFFFFU;
	c->m7_miss++;
	return ARENA_TCACHE_VA + (slot << 7);
}

static inline __attribute__((always_inline)) uint8_t m7_vram_byte(struct ppu_ctx *c, uint32_t addr)
{
	uint32_t blk = addr >> 7;
	uint32_t slot = blk & 31U;
	uint32_t key = 0x80000000U | blk;
	const uint8_t *p = (TCACHE_TAGS[slot << 1] == key)
	                 ? (ARENA_TCACHE_VA + (slot << 7))
	                 : m7_vram_miss(c, blk, slot);
	return p[addr & 127U];
}

static void draw_mode7_strip(struct ppu_ctx *c, int bg, uint8_t d0, uint8_t d1,
                             uint32_t m7_mask, uint32_t m7_pmask, int cm_mode)
{
	const uint16_t *pal = (c->band->r2130 & 1U)
	                    ? get_direct_col_map(c, 0U)
	                    : c->sram->screen_colors;

	uint32_t flags   = c->band->flags;
	int hflip        = (flags & AUX_PPU_FLAG_M7_HFLIP) ? 1 : 0;
	int vflip        = (flags & AUX_PPU_FLAG_M7_VFLIP) ? 1 : 0;
	uint32_t rep     = (flags >> AUX_PPU_FLAG_M7_REP_SH) & 3U;
	uint16_t fcol    = c->band->fixed_colour;

	uint32_t clipcount = c->cur_clip->count[bg];
	if (!clipcount) clipcount = 1U;

	for (uint32_t r = 0; r < c->strip_h; r++) {
		uint32_t line = c->strip_y0 + r;
		if (c->y_step == 2U && ((line & 1U) != c->y_parity))
			continue;

		const struct aux_snes_line_matrix *l = &ARENA_LMAT_VA[r];
		int32_t hoff = ((int32_t)ARENA_LDATA_VA[r].bg[0].hoffset << 19) >> 19;
		int32_t voff = ((int32_t)ARENA_LDATA_VA[r].bg[0].voffset << 19) >> 19;
		int32_t cx   = ((int32_t)l->centre_x << 19) >> 19;
		int32_t cy   = ((int32_t)l->centre_y << 19) >> 19;

		int32_t yy = vflip ? (255 - (int32_t)line) : (int32_t)line;
		yy += CLIP_10_BIT_SIGNED(voff - cy);

		int32_t BB = (int32_t)l->matrix_b * yy + (cx << 8);
		int32_t DD = (int32_t)l->matrix_d * yy + (cy << 8);

		uint16_t *scr_row  = c->cur_screen + (r << 8);
		uint8_t  *z_row    = c->cur_zbuf + (r << 8);
		const uint16_t *sub_row  = ARENA_SUBSCR_VA + (r << 8);
		const uint8_t  *subz_row = ARENA_SUBZ_VA + (r << 8);

		for (uint32_t clip = 0; clip < clipcount; clip++) {
			uint32_t left = 0U, right = 256U;
			if (c->cur_clip->count[bg]) {
				left  = c->cur_clip->left[clip][bg];
				right = c->cur_clip->right[clip][bg];
				if (right <= left) continue;
			}

			int32_t startx, endx, dir, aa, cc;
			if (hflip) {
				startx = (int32_t)right - 1;
				endx   = (int32_t)left - 1;
				dir    = -1;
				aa     = -l->matrix_a;
				cc     = -l->matrix_c;
			} else {
				startx = (int32_t)left;
				endx   = (int32_t)right;
				dir    = 1;
				aa     = l->matrix_a;
				cc     = l->matrix_c;
			}

			int32_t xx = startx + CLIP_10_BIT_SIGNED(hoff - cx);
			int32_t AA = (int32_t)l->matrix_a * xx + BB;
			int32_t CC = (int32_t)l->matrix_c * xx + DD;

			uint16_t *p = scr_row + left;
			uint8_t  *d = z_row + left;
			const uint16_t *sp = sub_row + left;
			const uint8_t  *sd = subz_row + left;

			for (int32_t x = startx; x != endx; x += dir, AA += aa, CC += cc, p++, d++, sp++, sd++) {
				if (!m7_pmask && d0 <= *d) continue;
				int32_t X = AA >> 8;
				int32_t Y = CC >> 8;
				uint32_t b;

				if (!rep) {
					X &= 0x3FF;
					Y &= 0x3FF;
				}
				if (((X | Y) & ~0x3FF) == 0) {
					uint32_t map_addr = (uint32_t)(((Y & ~7) << 5) + ((X >> 2) & ~1));
					uint32_t tile = m7_vram_byte(c, map_addr);
					uint32_t pix_addr = 1U + (tile << 7) + (uint32_t)(((Y & 7) << 4) + ((X & 7) << 1));
					b = m7_vram_byte(c, pix_addr);
				} else if (rep == 3U) {
					int32_t tx = (x + hoff) & 7;
					int32_t ty = (yy + cy) & 7;
					b = m7_vram_byte(c, 1U + (uint32_t)((ty << 4) + (tx << 1)));
				} else {
					continue;
				}

				uint8_t z1 = (b & m7_pmask) ? d1 : d0;
				if (z1 > *d && (b & m7_mask)) {
					uint16_t col = pal[b & m7_mask];
					if (cm_mode != CM_NONE)
						col = apply_cm_px(cm_mode, col, *sd, *sp, fcol);
					*p = col;
					*d = z1;
				}
			}
		}
	}
}

/* ============================================================================
 * Screen Render Pass (Main or Sub) + Backdrop Blend for Current 4-Line Strip
 * ============================================================================ */

static void render_screen_strip(struct ppu_ctx *c, uint16_t *screen, uint8_t *zbuf,
                                int sub, int force_no_add, uint8_t D)
{
	struct aux_snes_ppu_band *b = c->band;
	uint8_t mask = (uint8_t)(~b->bg_forced);
	uint8_t en;

	c->cur_screen = screen;
	c->cur_zbuf   = zbuf;
	if (!sub) {
		c->cur_clip = &c->sram->clip[0];
		en = b->r212c & mask;
	} else {
		c->cur_clip = &c->sram->clip[1];
		en = (((b->r2130 & 0x30U) != 0x30U) && (b->r2130 & 2U)) ? (b->r212d & mask) : 0U;
	}

	int no_add = sub | force_no_add;
	uint8_t r2131 = b->r2131;

	if (en & 0x10U) {
		select_cm(c, no_add || !(r2131 & 0x10U));
		draw_objs_strip(c, !sub, D);
	}

	switch (b->bg_mode) {
	case 0:
	case 1:
		if (en & 0x01U) {
			select_cm(c, no_add || !(r2131 & 0x01U));
			draw_bg_strip(c, b->bg_mode, 0U, (uint8_t)(D + 10U), (uint8_t)(D + 14U));
		}
		if (en & 0x02U) {
			select_cm(c, no_add || !(r2131 & 0x02U));
			draw_bg_strip(c, b->bg_mode, 1U, (uint8_t)(D + 9U), (uint8_t)(D + 13U));
		}
		if (en & 0x04U) {
			select_cm(c, no_add || !(r2131 & 0x04U));
			draw_bg_strip(c, b->bg_mode, 2U, (uint8_t)(D + 3U),
			              (uint8_t)(b->bg3_priority ? (D + 17U) : (D + 6U)));
		}
		if ((en & 0x08U) && b->bg_mode == 0U) {
			select_cm(c, no_add || !(r2131 & 0x08U));
			draw_bg_strip(c, 0U, 3U, (uint8_t)(D + 2U), (uint8_t)(D + 5U));
		}
		break;

	case 3:
		if (en & 0x01U) {
			select_cm(c, no_add || !(r2131 & 0x01U));
			draw_bg_strip(c, 3U, 0U, (uint8_t)(D + 5U), (uint8_t)(D + 13U));
		}
		if (en & 0x02U) {
			select_cm(c, no_add || !(r2131 & 0x02U));
			draw_bg_strip(c, 3U, 1U, (uint8_t)(D + 2U), (uint8_t)(D + 9U));
		}
		break;

	case 7:
		if ((en & 0x01U) || ((b->flags & AUX_PPU_FLAG_M7_EXTBG) && (en & 0x02U))) {
			uint32_t m7_mask, m7_pmask;
			uint8_t d0, d1;
			int bg;
			if ((b->flags & AUX_PPU_FLAG_M7_EXTBG) && (en & 0x02U)) {
				m7_mask  = 0x7FU;
				m7_pmask = 0x80U;
				d0 = (uint8_t)(((en & 0x01U) ? 5U : 1U) + D);
				d1 = (uint8_t)(9U + D);
				bg = 1;
			} else {
				m7_mask  = 0xFFU;
				m7_pmask = 0U;
				d0 = d1 = (uint8_t)(5U + D);
				bg = 0;
			}
			int m7_cm = CM_NONE;
			if (!no_add && (r2131 & 0x01U)) {
				switch (r2131 & 0xC0U) {
				case 0x00U: m7_cm = CM_ADD; break;
				case 0x40U: m7_cm = CM_ADD1_2; break;
				case 0x80U: m7_cm = CM_SUB; break;
				default:    m7_cm = CM_SUB1_2; break;
				}
			}
			draw_mode7_strip(c, bg, d0, d1, m7_mask, m7_pmask, m7_cm);
		}
		break;
	}
}

__attribute__((noinline))
static uint16_t blend_bd_px(int bd_mode, uint16_t back, uint16_t back_fixed, uint8_t sd, uint16_t sub_col)
{
	if (!sd) return back;
	if (sd == 1U) return back_fixed;
	if (bd_mode == 0) return color_sub1_2(back, sub_col);
	if (bd_mode == 1) return color_sub(back, sub_col);
	if (bd_mode == 2) return color_add1_2(back, sub_col);
	if (bd_mode == 3) return color_add(back, sub_col);
	return sub_col;
}

__attribute__((noinline))
static void blend_backdrop_row(uint16_t *p, const uint16_t *sub,
                               const uint8_t *d, const uint8_t *s, uint32_t len,
                               int bd_mode, uint16_t back, uint16_t back_fixed)
{
	const uint32_t back2 = (uint32_t)back | ((uint32_t)back << 16);
	const uint32_t bf2   = (uint32_t)back_fixed | ((uint32_t)back_fixed << 16);
	const uint8_t *e = d + len;

	while (d < e) {
		if (d + 4 <= e && (((uintptr_t)d & 3U) == 0)) {
			uint32_t w = *(const uint32_t *)d;
			if (((w - 0x01010101u) & ~w & 0x80808080u) == 0) {
				d += 4; p += 4; s += 4; sub += 4;
				continue;
			}
			if (w == 0u) {
				uint32_t sd4 = load_u32_ua(s);
				if (sd4 == 0u) {
					store_4px(p, back2, back2);
					d += 4; p += 4; s += 4; sub += 4;
					continue;
				}
				if (sd4 == 0x01010101u) {
					store_4px(p, bf2, bf2);
					d += 4; p += 4; s += 4; sub += 4;
					continue;
				}
				if (((sd4 - 0x02020202u) & 0x80808080u) == 0) {
					if (bd_mode == 0)      sub1_2_4px_mem(p, sub, back2, back2);
					else if (bd_mode == 1) sub_4px_mem(p, sub, back2, back2);
					else if (bd_mode == 2) store_4px(p, color_add1_2_2px(back2, load_u32_ua(sub)),
					                                    color_add1_2_2px(back2, load_u32_ua(sub + 2)));
					else if (bd_mode == 3) store_4px(p, color_add_2px(back2, load_u32_ua(sub)),
					                                    color_add_2px(back2, load_u32_ua(sub + 2)));
					else                   store_4px(p, load_u32_ua(sub), load_u32_ua(sub + 2));
					d += 4; p += 4; s += 4; sub += 4;
					continue;
				}
			}
		}
		if (*d == 0U)
			*p = blend_bd_px(bd_mode, back, back_fixed, *s, *sub);
		d++; p++; s++; sub++;
	}
}

/* Pull a DDR2 struct via DMAGP1 into idle ARENA_SCREEN staging, then word-copy into zero-wait SRAM */
__attribute__((noinline))
static void pull_meta_to_sram(uint32_t src_phys, void *sram_dst, uint32_t bytes)
{
	gp1_xfer(src_phys, ARENA_SCREEN_PA, bytes, bytes, bytes, bytes);
	copy_u32(sram_dst, ARENA_SCREEN_VA, bytes >> 2);
}

/* Selective 1 KB dirty-bitmask invalidation for persistent 128-slot TileCache */
__attribute__((noinline))
static void invalidate_dirty_tcache(uint32_t dlo, uint32_t dhi, int full_flush)
{
	if (full_flush || (dlo == 0xFFFFFFFFU && dhi == 0xFFFFFFFFU)) {
		for (uint32_t i = 0; i < 128U; i++)
			TCACHE_TAGS[i] = 0xFFFFFFFFU;
		return;
	}
	if ((dlo | dhi) == 0U)
		return;
	for (uint32_t i = 0; i < 128U; i++) {
		uint32_t tag = TCACHE_TAGS[i];
		if (tag == 0xFFFFFFFFU)
			continue;
		uint32_t kb = (tag & 0x80000000U) ? ((tag & 0x1FFU) >> 3)
		                                  : ((tag & 0xFFFFU) >> 10);
		uint32_t word = (kb < 32U) ? dlo : dhi;
		if (word & (1U << (kb & 31U)))
			TCACHE_TAGS[i] = 0xFFFFFFFFU;
	}
}

/* ============================================================================
 * Main Entry Point for Phase 2 Async Full-Frame Multi-Band AUX S-PPU Job
 * ============================================================================ */

void process_snes_ppu_job(struct aux_snes_hybrid_sram *sram)
{
	struct aux_snes_ppu_job *j = &sram->ppu_job;
	uint32_t n_bands = j->n_bands;
	if (n_bands == 0U || n_bands > AUX_SNES_MAX_BANDS)
		return;

	/* Selectively invalidate ONLY cached tiles in dirty 1 KB VRAM blocks! */
	invalidate_dirty_tcache(j->vram_dirty_lo, j->vram_dirty_hi,
	                        (j->flags & AUX_FRAME_FLAG_FLUSH_TC) ? 1 : 0);

	struct ppu_ctx ctx;
	ctx.sram        = sram;
	ctx.job         = j;
	ctx.band        = &sram->active_band;
	ctx.y_step      = (j->y_step == 2U) ? 2U : 1U;
	ctx.y_parity    = j->y_parity & 1U;
	ctx.dc_loaded   = -1;
	ctx.tmap_off0   = 0xFFFFFFFFU;
	ctx.tmap_off1   = 0xFFFFFFFFU;
	ctx.tiles_drawn = 0;
	ctx.tile_miss   = 0;
	ctx.m7_miss     = 0;

	int cur_pal  = -1;
	int cur_clip = -1;
	int cur_obj  = -1;
	uint32_t strips_done = 0;
	uint32_t bands_done  = 0;

	const struct aux_snes_clip *clip0 = &sram->clip[0];
	const struct aux_snes_clip *clip1 = &sram->clip[1];

	for (uint32_t bi = 0; bi < n_bands; bi++) {
		/* Pull 64-byte band descriptor into sram->active_band */
		pull_meta_to_sram(j->meta_phys
		                  + (uint32_t)offsetof(struct aux_snes_ppu_meta, bands)
		                  + (bi << 6),
		                  &sram->active_band, sizeof(struct aux_snes_ppu_band));

		struct aux_snes_ppu_band *b = &sram->active_band;
		uint32_t start_y = b->start_y;
		uint32_t end_y   = b->end_y;
		if (start_y > end_y || end_y >= 240U)
			continue;

		/* Pull deduplicated CGRAM / Clip / OAM into zero-wait SRAM ONLY when index changed! */
		if (b->pal_idx < AUX_SNES_MAX_PALS && (int)b->pal_idx != cur_pal) {
			pull_meta_to_sram(j->meta_phys
			                  + (uint32_t)offsetof(struct aux_snes_ppu_meta, pal_pool)
			                  + ((uint32_t)b->pal_idx << 9),
			                  sram->screen_colors, 512U);
			cur_pal = (int)b->pal_idx;
		}
		if (b->clip_idx < AUX_SNES_MAX_CLIPS && (int)b->clip_idx != cur_clip) {
			pull_meta_to_sram(j->meta_phys
			                  + (uint32_t)offsetof(struct aux_snes_ppu_meta, clip_pool)
			                  + (uint32_t)b->clip_idx * (uint32_t)sizeof(struct aux_snes_clip_pair),
			                  sram->clip, sizeof(struct aux_snes_clip_pair));
			cur_clip = (int)b->clip_idx;
		}
		if (b->obj_idx < AUX_SNES_MAX_OBJS && (int)b->obj_idx != cur_obj) {
			pull_meta_to_sram(j->meta_phys
			                  + (uint32_t)offsetof(struct aux_snes_ppu_meta, obj_pool)
			                  + ((uint32_t)b->obj_idx << 10),
			                  sram->obj_info, 1024U);
			cur_obj = (int)b->obj_idx;
		}

		int do_transp = (b->flags & AUX_PPU_FLAG_TRANSP) ? 1 : 0;
		int forced_blank = (b->flags & AUX_PPU_FLAG_BLANK) ? 1 : 0;
		int any_on_sub = (((b->r2130 & 0x30U) != 0x30U) && (b->r2130 & 2U) && (b->r212d & 0x1FU)) ? 1 : 0;
		int need_objs = ((b->r212c & 0x10U) || (do_transp && any_on_sub && (b->r212d & 0x10U)))
		              && !(b->bg_forced & 0x10U) && (b->obj_idx < AUX_SNES_MAX_OBJS);
		int is_mode7  = (b->bg_mode == 7U);

		for (uint32_t sy = start_y; sy <= end_y; sy += 4U) {
			uint32_t sh = end_y + 1U - sy;
			if (sh > 4U) sh = 4U;

			/* Skip strip if HalfRes parity draws 0 lines in this strip */
			uint32_t first_r = 0U, drawn_rows = sh;
			if (ctx.y_step == 2U) {
				if ((sy & 1U) != ctx.y_parity) first_r = 1U;
				if (first_r >= sh) continue;
				drawn_rows = ((sh - first_r) + 1U) >> 1;
			}

			ctx.strip_y0 = sy;
			ctx.strip_h  = sh;

			if (!forced_blank) {
				uint32_t ld_bytes = sh * (uint32_t)sizeof(struct aux_snes_line_data);
				gp1_xfer(j->meta_phys + (uint32_t)offsetof(struct aux_snes_ppu_meta, line_data)
				         + sy * (uint32_t)sizeof(struct aux_snes_line_data),
				         ARENA_LDATA_PA, ld_bytes, ld_bytes, ld_bytes, ld_bytes);

				if (is_mode7) {
					uint32_t lm_bytes = sh * (uint32_t)sizeof(struct aux_snes_line_matrix);
					gp1_xfer(j->meta_phys + (uint32_t)offsetof(struct aux_snes_ppu_meta, line_matrix)
					         + sy * (uint32_t)sizeof(struct aux_snes_line_matrix),
					         ARENA_LMAT_PA, lm_bytes, lm_bytes, lm_bytes, lm_bytes);
				}
				if (need_objs) {
					uint32_t ol_bytes = sh * (uint32_t)sizeof(struct aux_snes_obj_line);
					gp1_xfer(j->meta_phys + (uint32_t)offsetof(struct aux_snes_ppu_meta, obj_lines)
					         + sy * (uint32_t)sizeof(struct aux_snes_obj_line),
					         ARENA_OBJLN_PA, ol_bytes, ol_bytes, ol_bytes, ol_bytes);
				}
			}

			if (do_transp) {
				if (clip1->count[5]) {
					for (uint32_t r = first_r; r < sh; r += ctx.y_step) {
						fill_u32(ARENA_SUBZ_VA + (r << 8), 0U, 64U);
						fill_u32(ARENA_ZBUF_VA + (r << 8), 0U, 64U);
						if (clip0->count[5])
							fill_u32(ARENA_SUBSCR_VA + (r << 8), 0U, 128U);
						for (uint32_t ci = 0; ci < clip1->count[5]; ci++) {
							uint32_t l = clip1->left[ci][5], rr = clip1->right[ci][5];
							if (rr > l) {
								fill_bytes(ARENA_SUBZ_VA + (r << 8) + l, 1U, rr - l);
								if (clip0->count[5]) {
									uint16_t *p = ARENA_SUBSCR_VA + (r << 8) + l;
									uint16_t *q = ARENA_SUBSCR_VA + (r << 8) + rr;
									uint16_t fc = b->fixed_colour;
									while (p < q) *p++ = fc;
								}
							}
						}
					}
				} else {
					uint32_t fc2 = (uint32_t)b->fixed_colour | ((uint32_t)b->fixed_colour << 16);
					for (uint32_t r = first_r; r < sh; r += ctx.y_step) {
						fill_u32(ARENA_ZBUF_VA + (r << 8), 0U, 64U);
						fill_u32(ARENA_SUBZ_VA + (r << 8), 0x01010101U, 64U);
						if (clip0->count[5])
							fill_u32(ARENA_SUBSCR_VA + (r << 8), fc2, 128U);
					}
				}

				if (any_on_sub)
					render_screen_strip(&ctx, ARENA_SUBSCR_VA, ARENA_SUBZ_VA, 1, 1, SUB_SCREEN_DEPTH);

				if (clip0->count[5]) {
					for (uint32_t r = first_r; r < sh; r += ctx.y_step) {
						uint16_t *p = ARENA_SCREEN_VA + (r << 8);
						const uint16_t *sp = ARENA_SUBSCR_VA + (r << 8);
						const uint8_t  *sd = ARENA_SUBZ_VA + (r << 8);
						for (uint32_t x = 0; x < 256U; x++)
							p[x] = (sd[x] > 1U) ? sp[x] : 0U;
					}
				}

				render_screen_strip(&ctx, ARENA_SCREEN_VA, ARENA_ZBUF_VA, 0, 0, MAIN_SCREEN_DEPTH);

				if (b->r2131 & (1U << 5)) {
					uint16_t back = b->back_colour;
					uint16_t back_fixed;
					int bd_mode;
					int do_blend = 1;
					if (b->r2131 & 0x80U) {
						back_fixed = color_sub(back, b->fixed_colour);
						bd_mode = (b->r2131 & 0x40U) ? 0 : 1;
					} else if (b->r2131 & 0x40U) {
						back_fixed = color_add(back, b->fixed_colour);
						bd_mode = 2;
					} else if (back != 0U) {
						back_fixed = color_add(back, b->fixed_colour);
						bd_mode = 3;
					} else {
						back_fixed = b->fixed_colour;
						bd_mode = 4;
						if (clip0->count[5]) do_blend = 0;
					}

					if (do_blend) {
						uint32_t cnt = clip0->count[5] ? clip0->count[5] : 1U;
						for (uint32_t r = first_r; r < sh; r += ctx.y_step) {
							for (uint32_t ci = 0; ci < cnt; ci++) {
								uint32_t l = clip0->count[5] ? clip0->left[ci][5]  : 0U;
								uint32_t rr = clip0->count[5] ? clip0->right[ci][5] : 256U;
								if (rr <= l) continue;
								blend_backdrop_row(ARENA_SCREEN_VA + (r << 8) + l,
								                   ARENA_SUBSCR_VA + (r << 8) + l,
								                   ARENA_ZBUF_VA   + (r << 8) + l,
								                   ARENA_SUBZ_VA   + (r << 8) + l,
								                   rr - l, bd_mode, back, back_fixed);
							}
						}
					}
				} else {
					uint16_t back = b->back_colour;
					uint32_t cnt = clip0->count[5] ? clip0->count[5] : 1U;
					for (uint32_t r = first_r; r < sh; r += ctx.y_step) {
						for (uint32_t ci = 0; ci < cnt; ci++) {
							uint32_t l = clip0->count[5] ? clip0->left[ci][5]  : 0U;
							uint32_t rr = clip0->count[5] ? clip0->right[ci][5] : 256U;
							uint16_t *p = ARENA_SCREEN_VA + (r << 8) + l;
							const uint8_t *d = ARENA_ZBUF_VA + (r << 8) + l;
							for (uint32_t x = l; x < rr; x++, p++, d++) {
								if (*d == 0U) *p = back;
							}
						}
					}
				}
			} else {
				uint16_t back = forced_blank ? 0U : b->back_colour;
				uint32_t back2 = (uint32_t)back | ((uint32_t)back << 16);

				if (clip0->count[5]) {
					for (uint32_t r = first_r; r < sh; r += ctx.y_step) {
						fill_u32(ARENA_SCREEN_VA + (r << 8), 0U, 128U);
						for (uint32_t ci = 0; ci < clip0->count[5]; ci++) {
							uint32_t l = clip0->left[ci][5], rr = clip0->right[ci][5];
							if (rr > l) {
								uint16_t *p = ARENA_SCREEN_VA + (r << 8) + l;
								uint16_t *q = ARENA_SCREEN_VA + (r << 8) + rr;
								while (p < q) *p++ = back;
							}
						}
					}
				} else {
					for (uint32_t r = first_r; r < sh; r += ctx.y_step)
						fill_u32(ARENA_SCREEN_VA + (r << 8), back2, 128U);
				}

				if (!forced_blank) {
					for (uint32_t r = first_r; r < sh; r += ctx.y_step)
						fill_u32(ARENA_ZBUF_VA + (r << 8), 0U, 64U);
					render_screen_strip(&ctx, ARENA_SCREEN_VA, ARENA_ZBUF_VA, 0, 1, SUB_SCREEN_DEPTH);
				}
			}

			/* Push finished strip to DDR2 AuxScreen via DMAGP1 (2D stride handles HalfRes cleanly!) */
			if (ctx.y_step == 1U) {
				uint32_t bytes = sh * 512U;
				gp1_xfer(ARENA_SCREEN_PA, j->screen_phys + sy * 512U, 512U, 512U, 512U, bytes);
			} else {
				uint32_t bytes = drawn_rows * 512U;
				gp1_xfer(ARENA_SCREEN_PA + first_r * 512U,
				         j->screen_phys + (sy + first_r) * 512U,
				         1024U, 1024U, 512U, bytes);
			}
			strips_done++;
#ifndef SNES_PPU_AUX_HOST_TEST
			/* Preemptively service high-priority S-DSP audio slices between 4-line PPU strips! */
			if (sram->submit_seq != sram->done_seq)
				aux_poll_dsp();
#endif
		}
		bands_done++;
	}

	j->aux_strips_done = strips_done;
	j->aux_tiles_drawn = ctx.tiles_drawn;
	j->aux_tile_miss   = ctx.tile_miss;
	j->aux_m7_miss     = ctx.m7_miss;
	j->aux_bands_done  = bands_done;
}
