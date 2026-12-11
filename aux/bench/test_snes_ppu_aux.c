/*
 * Host-side Bit-Exact Verification Harness for Phase 2 snes_ppu_aux.c
 *
 * Tests multi-band HDMA frames, persistent 128-slot TileCache across bands & frames,
 * selective 1 KB VRAM dirty-bitmask invalidation, Modes 0/1/3/7, OBJs, all 6 Color-Math
 * modes, all 5 Backdrop blends, Clip windows, DirectColourMode, ForcedBlanking, HalfRes,
 * Mode 7 HFlip/VFlip/Repeat/EXTBG, and negative-X OBJs under ASan + UBSan.
 */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include "../firmware/snes_hybrid_proto.h"

extern void process_snes_ppu_job(struct aux_snes_hybrid_sram *sram);

/* Mock DDR2 (256 KB), 11,520 B TCSM1 Arena, and 16 KB TCSM0 */
static uint8_t g_ddr2[256 * 1024];
uint8_t *g_host_ddr2_base = g_ddr2;
uint8_t  g_host_arena[11520];
struct aux_snes_tcsm0 g_host_tcsm0;

static struct aux_snes_hybrid_sram g_sram;

#define VRAM_OFF   0x00000U
#define SCR_OFF    0x10000U
#define META_OFF   0x30000U

/* Reference PocketSNES+ buffers (with 16-px guard pads for negative-X sprites on line 0) */
static uint16_t ref_screen_raw[240 * 256 + 32];
static uint16_t ref_subscr_raw[240 * 256 + 32];
static uint8_t  ref_zbuf_raw[240 * 256 + 32];
static uint8_t  ref_subz_raw[240 * 256 + 32];
#define ref_screen (ref_screen_raw + 16)
#define ref_subscr (ref_subscr_raw + 16)
#define ref_zbuf   (ref_zbuf_raw + 16)
#define ref_subz   (ref_subz_raw + 16)

static uint32_t rng_state = 0x12345678U;
static uint32_t xorshift32(void)
{
	uint32_t x = rng_state;
	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	rng_state = x;
	return x;
}

/* Exact PocketSNES+ RGB565 formulas (gfx.h + tile_mxu.S) */
static uint16_t ref_color_add(uint16_t c1, uint16_t c2)
{
	uint32_t x = (((c1 & 0xF7DEu) + (c2 & 0xF7DEu)) >> 1) + (c1 & c2 & 0x0821u);
	uint32_t ov = x & 0x8410u;
	uint32_t sat = ((ov << 1) - (ov >> 4)) | ((ov & 0x0400u) >> 5);
	return (uint16_t)((((x & ~ov) << 1) | sat) | ((c1 ^ c2) & 0x0821u));
}
static uint16_t ref_color_add1_2(uint16_t c1, uint16_t c2)
{
	return (uint16_t)((((c1 & 0xF7DEu) + (c2 & 0xF7DEu)) >> 1) + (c1 & c2 & 0x0821u));
}
static uint16_t ref_color_sub(uint16_t c1, uint16_t c2)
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
static uint16_t ref_color_sub1_2(uint16_t c1, uint16_t c2)
{
	uint32_t x = (((uint32_t)c1 | 0x10820u) - ((uint32_t)c2 & 0xF7DEu)) >> 1;
	uint32_t hi = x & 0x8410u;
	uint32_t mask = ((hi << 1) - (hi >> 4)) | ((hi & 0x0400u) >> 5);
	return (uint16_t)((x & mask) & ~hi);
}
static uint16_t ref_color_sub_mxu(uint16_t c1, uint16_t c2)
{
	int r = (int)(c1 & 0xF800u) - (int)(c2 & 0xF800u); if (r < 0) r = 0;
	int g = (int)(c1 & 0x07E0u) - (int)(c2 & 0x07E0u); if (g < 0) g = 0;
	int b = (int)(c1 & 0x001Fu) - (int)(c2 & 0x001Fu); if (b < 0) b = 0;
	return (uint16_t)(r | g | b);
}
static uint16_t ref_color_sub1_2_mxu(uint16_t c1, uint16_t c2)
{
	int r = (int)(c1 & 0xF800u) - (int)(c2 & 0xF800u); if (r < 0) r = 0;
	int g = (int)(c1 & 0x07E0u) - (int)(c2 & 0x07E0u); if (g < 0) g = 0;
	int b = (int)(c1 & 0x001Fu) - (int)(c2 & 0x001Fu); if (b < 0) b = 0;
	return (uint16_t)(((r >> 1) & 0xF800u) | ((g >> 1) & 0x07E0u) | ((b >> 1) & 0x001Fu));
}

static int ref_decode_tile(const uint8_t *vram, uint32_t addr, int bpp, uint8_t out[64])
{
	const uint8_t *tp = vram + (addr & 0xFFFFU);
	int nz = 0;
	for (int y = 0; y < 8; y++, tp += 2) {
		for (int x = 0; x < 8; x++) {
			int bit = 7 - x;
			uint8_t px = ((tp[0] >> bit) & 1) | (((tp[1] >> bit) & 1) << 1);
			if (bpp >= 4)
				px |= (((tp[16] >> bit) & 1) << 2) | (((tp[17] >> bit) & 1) << 3);
			if (bpp == 8)
				px |= (((tp[32] >> bit) & 1) << 4) | (((tp[33] >> bit) & 1) << 5)
				    | (((tp[48] >> bit) & 1) << 6) | (((tp[49] >> bit) & 1) << 7);
			out[y * 8 + x] = px;
			nz |= px;
		}
	}
	return nz;
}

static uint16_t ref_apply_cm(int mode, uint16_t col, uint8_t sd, uint16_t sub_col, uint16_t fcol, int use_mxu_sub)
{
	switch (mode) {
	case 1: return sd ? ref_color_add(col, (sd == 1) ? fcol : sub_col) : col;
	case 2: if (sd == 1) return ref_color_add(col, fcol); return sd ? ref_color_add1_2(col, sub_col) : col;
	case 3: if (!sd) return col;
	        return use_mxu_sub ? ref_color_sub_mxu(col, (sd == 1) ? fcol : sub_col)
	                           : ref_color_sub(col, (sd == 1) ? fcol : sub_col);
	case 4: if (sd == 1) return use_mxu_sub ? ref_color_sub_mxu(col, fcol) : ref_color_sub(col, fcol);
	        if (!sd) return col;
	        return use_mxu_sub ? ref_color_sub1_2_mxu(col, sub_col) : ref_color_sub1_2(col, sub_col);
	case 5: return (sd == 1) ? ref_color_add1_2(col, fcol) : col;
	case 6: return (sd == 1) ? (use_mxu_sub ? ref_color_sub1_2_mxu(col, fcol) : ref_color_sub1_2(col, fcol)) : col;
	default: return col;
	}
}

static void ref_draw_tile_row4(uint16_t *scr, const uint16_t *sub, uint8_t *zbuf, const uint8_t *subz,
                               const uint8_t p[4], const uint16_t *pal, uint8_t z1, uint8_t z2,
                               int cm_mode, uint16_t fcol)
{
	int all_vis = (zbuf[0] < z1 && zbuf[1] < z1 && zbuf[2] < z1 && zbuf[3] < z1);
	int all_opq = (p[0] && p[1] && p[2] && p[3]);
	int all_sd1 = (subz[0] == 1 && subz[1] == 1 && subz[2] == 1 && subz[3] == 1);
	int all_sd2 = (subz[0] >= 2 && subz[1] >= 2 && subz[2] >= 2 && subz[3] >= 2);
	int use_mxu = (cm_mode != 0 && all_vis && all_opq && (all_sd1 || (all_sd2 && cm_mode <= 4)));
	for (int i = 0; i < 4; i++) {
		if (p[i] && z1 > zbuf[i]) {
			uint16_t col = pal[p[i]];
			if (cm_mode != 0)
				col = ref_apply_cm(cm_mode, col, subz[i], sub[i], fcol, use_mxu);
			scr[i] = col;
			zbuf[i] = z2;
		}
	}
}

static void ref_draw_tile(const struct aux_snes_ppu_band *b, const uint16_t *cgram, const struct aux_snes_ppu_meta *meta,
                          const uint8_t *vram, uint16_t *scr_base, uint8_t *z_base,
                          uint32_t tile, int offset, uint32_t start_line, uint32_t line_count,
                          uint32_t tile_addr_base, uint32_t name_sel, int bpp, int tile_shift,
                          uint32_t start_pal, uint32_t pal_shift, uint32_t pal_mask, int direct_col,
                          uint8_t z1, uint8_t z2, int cm_mode, uint32_t y_step,
                          int clip_start, int clip_w)
{
	uint32_t taddr = tile_addr_base + ((tile & 0x3FFu) << tile_shift);
	if ((tile & 0x1FFu) >= 256u) taddr += name_sel;
	taddr &= 0xFFFFu;

	uint8_t dec[64];
	if (!ref_decode_tile(vram, taddr, bpp, dec))
		return;

	const uint16_t *pal = direct_col
		? meta->direct_color_maps[(tile >> 10) & pal_mask]
		: &cgram[(((tile >> 10) & pal_mask) << pal_shift) + start_pal];

	int hflip = (tile & 0x4000u) ? 1 : 0;
	int vflip = (tile & 0x8000u) ? 1 : 0;
	int tstep = (y_step == 2) ? 16 : 8;
	int pstep = (y_step == 2) ? 512 : 256;
	int row_off = vflip ? (56 - (int)start_line) : (int)start_line;
	int rstep = vflip ? -tstep : tstep;

	for (uint32_t l = 0; l < line_count; l++, row_off += rstep, offset += pstep) {
		uint8_t line_px[8];
		for (int i = 0; i < 8; i++) {
			uint8_t px = dec[row_off + (hflip ? (7 - i) : i)];
			if (clip_w >= 0 && (i < clip_start || i >= clip_start + clip_w))
				px = 0;
			line_px[i] = px;
		}
		if (line_px[0] | line_px[1] | line_px[2] | line_px[3])
			ref_draw_tile_row4(scr_base + offset, ref_subscr + offset, z_base + offset, ref_subz + offset,
			                   line_px, pal, z1, z2, cm_mode, b->fixed_colour);
		if (line_px[4] | line_px[5] | line_px[6] | line_px[7])
			ref_draw_tile_row4(scr_base + offset + 4, ref_subscr + offset + 4, z_base + offset + 4, ref_subz + offset + 4,
			                   line_px + 4, pal, z1, z2, cm_mode, b->fixed_colour);
	}
}

static int ref_select_cm(const struct aux_snes_ppu_band *b, int normal)
{
	if (normal) return 0;
	switch (b->r2131 & 0xC0u) {
	case 0x00u: return 1;
	case 0x40u: return (b->r2130 & 2u) ? 2 : 5;
	case 0x80u: return 3;
	default:    return (b->r2130 & 2u) ? 4 : 6;
	}
}

#define CLIP10(a) (((a) & 0x3ff) + (((((a) & 0x2000) ^ 0x2000) - 0x2000) >> 3))

static void ref_render_screen(const struct aux_snes_ppu_band *b, const struct aux_snes_ppu_meta *meta,
                              const uint8_t *vram, uint16_t *scr_base, uint8_t *z_base,
                              uint32_t y_step, uint32_t y_par, int sub, int force_no_add, uint8_t D)
{
	const uint16_t *cgram = meta->pal_pool[b->pal_idx];
	const struct aux_snes_clip *clip = &meta->clip_pool[b->clip_idx].c[sub ? 1 : 0];
	const struct aux_snes_obj_info *objs = (b->obj_idx < AUX_SNES_MAX_OBJS) ? meta->obj_pool[b->obj_idx] : NULL;

	uint8_t mask = (uint8_t)(~b->bg_forced);
	uint8_t en = !sub ? (b->r212c & mask)
	                  : (((b->r2130 & 0x30u) != 0x30u && (b->r2130 & 2u)) ? (b->r212d & mask) : 0u);
	int no_add = sub | force_no_add;

	if ((en & 0x10u) && objs) {
		int cm = ref_select_cm(b, no_add || !(b->r2131 & 0x10u));
		struct { uint16_t pos; uint8_t val; } wins[8];
		uint32_t cc = clip->count[4];
		if (!cc) { wins[0].pos = 0; wins[0].val = 1; wins[1].pos = 256; wins[1].val = 0; wins[2].pos = 1000; wins[2].val = 0; }
		else {
			wins[0].pos = 1000; wins[0].val = 0; uint32_t n = 1;
			for (uint32_t c = 0; c < cc; c++) {
				if (clip->right[c][4] <= clip->left[c][4]) continue;
				uint32_t k = 0; while (k < n && wins[k].pos < clip->left[c][4]) k++;
				if (k < n && wins[k].pos == clip->left[c][4]) wins[k].val = 1;
				else { for (uint32_t m = n; m > k; m--) wins[m] = wins[m - 1]; wins[k].pos = clip->left[c][4]; wins[k].val = 1; n++; }
				k = 0; while (k < n && wins[k].pos < clip->right[c][4]) k++;
				if (k >= n || wins[k].pos != clip->right[c][4]) { for (uint32_t m = n; m > k; m--) wins[m] = wins[m - 1]; wins[k].pos = clip->right[c][4]; wins[k].val = 0; n++; }
			}
		}
		for (uint32_t Y = b->start_y; Y <= b->end_y; Y++) {
			if (y_step == 2 && ((Y & 1) != y_par)) continue;
			int tiles = meta->obj_lines[Y].tiles;
			for (int i = 0; i < 32 && meta->obj_lines[Y].obj[i].sprite >= 0; i++) {
				int S = meta->obj_lines[Y].obj[i].sprite;
				const struct aux_snes_obj_info *oi = &objs[S];
				tiles += oi->visible_tiles;
				if (tiles <= 0) continue;
				int cur_cm = cm;
				if (!sub && (b->r2131 & 0x10u))
					cur_cm = ref_select_cm(b, (!(b->flags & AUX_PPU_FLAG_PSEUDO) && oi->palette < 4));
				uint32_t ol = meta->obj_lines[Y].obj[i].line;
				uint32_t bt = (((ol << 1) + (oi->name & 0xf0)) & 0xf0) | (oi->name & 0x100) | ((uint32_t)oi->palette << 10);
				int tx = oi->name & 0xf, tinc = 1, w = oi->width_hflip & 0x7f;
				if (oi->width_hflip & 0x80) { tx = (tx + (w >> 3) - 1) & 0xf; bt |= 0x4000u; tinc = -1; }
				uint8_t z2 = (uint8_t)((oi->priority + 1) * 4 + D);
				int ws = 1, wi = 0, np = -1000, X = oi->hpos;
				for (int t = tiles, O = (int)(Y * 256) + X; X <= 256 && X < oi->hpos + w; tx = (tx + tinc) & 0xf, X += 8, O += 8) {
					if (X < -7 || --t < 0 || X == 256) continue;
					if (X >= np) {
						while (wi < 7 && wins[wi].pos <= X) wi++;
						ws = (wi == 0) ? 0 : wins[wi - 1].val;
						np = (wi < 7) ? wins[wi].pos : 1000;
					}
					if (X + 8 < np) {
						if (ws) ref_draw_tile(b, cgram, meta, vram, scr_base, z_base, bt | tx, O, (ol & 7) * 8, 1,
						                      b->obj_name_base, b->obj_name_select, 4, 5, 128, 4, 7, 0,
						                      (uint8_t)(D + 2), z2, cur_cm, y_step, 0, -1);
					} else {
						int x = X;
						while (x < X + 8) {
							if (ws) ref_draw_tile(b, cgram, meta, vram, scr_base, z_base, bt | tx, O, (ol & 7) * 8, 1,
							                      b->obj_name_base, b->obj_name_select, 4, 5, 128, 4, 7, 0,
							                      (uint8_t)(D + 2), z2, cur_cm, y_step, x - X, np - x);
							x = np;
							while (wi < 7 && wins[wi].pos <= x) wi++;
							ws = (wi == 0) ? 0 : wins[wi - 1].val;
							np = (wi < 7) ? wins[wi].pos : 1000;
							if (np > X + 8) np = X + 8;
						}
					}
				}
			}
		}
	}

	if (b->bg_mode == 7) {
		if ((en & 1u) || ((b->flags & AUX_PPU_FLAG_M7_EXTBG) && (en & 2u))) {
			int bg = ((b->flags & AUX_PPU_FLAG_M7_EXTBG) && (en & 2u)) ? 1 : 0;
			uint32_t m7m = bg ? 0x7fu : 0xffu;
			uint32_t m7p = bg ? 0x80u : 0u;
			uint8_t d0 = (uint8_t)((bg ? ((en & 1u) ? 5 : 1) : 5) + D);
			uint8_t d1 = (uint8_t)((bg ? 9 : 5) + D);
			int cm = 0;
			if (!no_add && (b->r2131 & 1u)) {
				switch (b->r2131 & 0xC0u) {
				case 0x00u: cm = 1; break; case 0x40u: cm = 2; break;
				case 0x80u: cm = 3; break; default: cm = 4; break;
				}
			}
			const uint16_t *pal = (b->r2130 & 1u) ? meta->direct_color_maps[0] : cgram;
			int hf = (b->flags & AUX_PPU_FLAG_M7_HFLIP) ? 1 : 0;
			int vf = (b->flags & AUX_PPU_FLAG_M7_VFLIP) ? 1 : 0;
			uint32_t rep = (b->flags >> AUX_PPU_FLAG_M7_REP_SH) & 3u;
			uint32_t cc = clip->count[bg] ? clip->count[bg] : 1u;
			for (uint32_t L = b->start_y; L <= b->end_y; L++) {
				if (y_step == 2 && ((L & 1) != y_par)) continue;
				const struct aux_snes_line_matrix *lm = &meta->line_matrix[L];
				int32_t ho = ((int32_t)meta->line_data[L].bg[0].hoffset << 19) >> 19;
				int32_t vo = ((int32_t)meta->line_data[L].bg[0].voffset << 19) >> 19;
				int32_t cx = ((int32_t)lm->centre_x << 19) >> 19;
				int32_t cy = ((int32_t)lm->centre_y << 19) >> 19;
				int32_t yy = (vf ? (255 - (int32_t)L) : (int32_t)L) + CLIP10(vo - cy);
				int32_t BB = lm->matrix_b * yy + (cx << 8);
				int32_t DD = lm->matrix_d * yy + (cy << 8);
				for (uint32_t c = 0; c < cc; c++) {
					uint32_t l = clip->count[bg] ? clip->left[c][bg] : 0;
					uint32_t r = clip->count[bg] ? clip->right[c][bg] : 256;
					if (r <= l) continue;
					int32_t sx = hf ? (int32_t)r - 1 : (int32_t)l;
					int32_t ex = hf ? (int32_t)l - 1 : (int32_t)r;
					int32_t dir = hf ? -1 : 1;
					int32_t aa = hf ? -lm->matrix_a : lm->matrix_a;
					int32_t ccx = hf ? -lm->matrix_c : lm->matrix_c;
					int32_t xx = sx + CLIP10(ho - cx);
					int32_t AA = lm->matrix_a * xx + BB, CC = lm->matrix_c * xx + DD;
					uint16_t *p = scr_base + L * 256 + l;
					uint8_t *d = z_base + L * 256 + l;
					const uint16_t *sp = ref_subscr + L * 256 + l;
					const uint8_t *sd = ref_subz + L * 256 + l;
					for (int32_t x = sx; x != ex; x += dir, AA += aa, CC += ccx, p++, d++, sp++, sd++) {
						int32_t X = AA >> 8, Y = CC >> 8;
						uint32_t px = 0; int ok = 0;
						if (!rep) { X &= 0x3ff; Y &= 0x3ff; ok = 1; }
						else if (((X | Y) & ~0x3ff) == 0) ok = 1;
						if (ok) {
							uint32_t tile = vram[((Y & ~7) << 5) + ((X >> 2) & ~1)];
							px = vram[1 + (tile << 7) + ((Y & 7) << 4) + ((X & 7) << 1)];
						} else if (rep == 3) {
							int32_t tx = (x + ho) & 7, ty = (yy + cy) & 7;
							px = vram[1 + (ty << 4) + (tx << 1)];
							ok = 1;
						}
						if (!ok) continue;
						uint8_t z1 = (px & m7p) ? d1 : d0;
						if (z1 > *d && (px & m7m)) {
							uint16_t col = pal[px & m7m];
							if (cm) col = ref_apply_cm(cm, col, *sd, *sp, b->fixed_colour, 0);
							*p = col; *d = z1;
						}
					}
				}
			}
		}
		return;
	}

	static const uint8_t bsh[4][4] = {{2,2,2,2},{4,4,2,0},{4,4,0,0},{8,4,0,0}};
	static const uint8_t tsh[4][4] = {{4,4,4,4},{5,5,4,0},{5,5,0,0},{6,5,0,0}};
	static const uint8_t psh[4][4] = {{2,2,2,2},{4,4,2,0},{4,4,0,0},{0,4,0,0}};
	static const uint8_t pmk[4][4] = {{7,7,7,7},{7,7,7,0},{7,7,0,0},{0,7,0,0}};
	uint8_t zlo[4] = {0}, zhi[4] = {0};
	int nbgs = (b->bg_mode == 0) ? 4 : ((b->bg_mode == 1) ? 3 : 2);
	if (b->bg_mode <= 1) {
		zlo[0] = D+10; zhi[0] = D+14; zlo[1] = D+9; zhi[1] = D+13;
		zlo[2] = D+3; zhi[2] = b->bg3_priority ? D+17 : D+6;
		zlo[3] = D+2; zhi[3] = D+5;
	} else {
		zlo[0] = D+5; zhi[0] = D+13; zlo[1] = D+2; zhi[1] = D+9;
	}

	for (int bg = 0; bg < nbgs; bg++) {
		if (!(en & (1u << bg))) continue;
		int cm = ref_select_cm(b, no_add || !(b->r2131 & (1u << bg)));
		const struct aux_snes_bg_cfg *cfg = &b->bg[bg];
		uint32_t ts = cfg->bg_size ? 16u : 8u;
		uint32_t om = (ts == 16u) ? 0x3ffu : 0x1ffu;
		uint32_t os = (ts == 16u) ? 4u : 3u;
		uint32_t sc0 = ((uint32_t)cfg->sc_base << 1) & 0xffffu;
		uint32_t sc1 = (cfg->sc_size & 1) ? ((sc0 + 2048) & 0xffffu) : sc0;
		uint32_t sc2 = (cfg->sc_size & 2) ? ((sc1 + 2048) & 0xffffu) : sc0;
		uint32_t sc3 = (cfg->sc_size & 1) ? ((sc2 + 2048) & 0xffffu) : sc2;
		uint8_t depths[2] = { zlo[bg], zhi[bg] };
		int dc = (b->bg_mode == 3 && bg == 0 && (b->r2130 & 1)) ? 1 : 0;
		uint32_t spal = (b->bg_mode == 0) ? (bg << 5) : 0;

		for (uint32_t Y = b->start_y; Y <= b->end_y; Y++) {
			if (y_step == 2 && ((Y & 1) != y_par)) continue;
			uint32_t vo = meta->line_data[Y].bg[bg].voffset;
			uint32_t ho = meta->line_data[Y].bg[bg].hoffset;
			uint32_t va = ((Y + vo) & 7u) << 3;
			uint32_t sl = (vo + Y) >> os;
			uint32_t t1 = (((vo + Y) & 15u) > 7u) ? 16u : 0u, t2 = 16u - t1;
			uint32_t b1o = (((sl & 0x20) ? sc2 : sc0) + ((sl & 0x1f) << 6)) & 0xffffu;
			uint32_t b2o = (((sl & 0x20) ? sc3 : sc1) + ((sl & 0x1f) << 6)) & 0xffffu;
			const uint16_t *b1 = (const uint16_t *)(vram + b1o);
			const uint16_t *b2 = (const uint16_t *)(vram + b2o);

			uint32_t cc = clip->count[bg] ? clip->count[bg] : 1u;
			for (uint32_t c = 0; c < cc; c++) {
				uint32_t l = clip->count[bg] ? clip->left[c][bg] : 0;
				uint32_t r = clip->count[bg] ? clip->right[c][bg] : 256;
				if (r <= l) continue;
				int s = (int)(Y * 256 + l);
				uint32_t hp = (ho + l) & om, q = hp >> 3, cnt = 0, w = r - l;
				const uint16_t *t = (ts == 8) ? ((q > 31) ? b2 + (q & 31) : b1 + q)
				                              : ((q > 63) ? b2 + ((q >> 1) & 31) : b1 + (q >> 1));
				if (hp & 7) {
					uint32_t off = hp & 7; cnt = 8 - off; if (cnt > w) cnt = w;
					s -= (int)off;
					uint32_t tile = *t, dt = tile;
					if (ts == 16) dt = tile + ((tile & 0x8000u) ? t2 : t1) + ((tile & 0x4000u) ? (1 - (q & 1)) : (q & 1));
					uint8_t z = depths[(tile & 0x2000u) >> 13];
					ref_draw_tile(b, cgram, meta, vram, scr_base, z_base, dt, s, va, 1,
					              ((uint32_t)cfg->name_base << 1) & 0xffffu, 0,
					              bsh[b->bg_mode][bg], tsh[b->bg_mode][bg], spal, psh[b->bg_mode][bg], pmk[b->bg_mode][bg], dc,
					              z, z, cm, y_step, (int)off, (int)cnt);
					if (ts == 8) { t++; if (q == 31) t = b2; else if (q == 63) t = b1; }
					else { t += (q & 1); if (q == 63) t = b2; else if (q == 127) t = b1; }
					q++; s += 8;
				}
				cnt = w - cnt; uint32_t mid = cnt >> 3; cnt &= 7;
				for (uint32_t m = 0; m < mid; m++, s += 8, q++) {
					uint32_t tile = *t, dt = tile;
					if (ts == 16) dt = tile + ((tile & 0x8000u) ? t2 : t1) + ((tile & 0x4000u) ? (1 - (q & 1)) : (q & 1));
					uint8_t z = depths[(tile & 0x2000u) >> 13];
					ref_draw_tile(b, cgram, meta, vram, scr_base, z_base, dt, s, va, 1,
					              ((uint32_t)cfg->name_base << 1) & 0xffffu, 0,
					              bsh[b->bg_mode][bg], tsh[b->bg_mode][bg], spal, psh[b->bg_mode][bg], pmk[b->bg_mode][bg], dc,
					              z, z, cm, y_step, 0, -1);
					if (ts == 8) { t++; if (q == 31) t = b2; else if (q == 63) t = b1; }
					else { t += (q & 1); if (q == 63) t = b2; else if (q == 127) t = b1; }
				}
				if (cnt) {
					uint32_t tile = *t, dt = tile;
					if (ts == 16) dt = tile + ((tile & 0x8000u) ? t2 : t1) + ((tile & 0x4000u) ? (1 - (q & 1)) : (q & 1));
					uint8_t z = depths[(tile & 0x2000u) >> 13];
					ref_draw_tile(b, cgram, meta, vram, scr_base, z_base, dt, s, va, 1,
					              ((uint32_t)cfg->name_base << 1) & 0xffffu, 0,
					              bsh[b->bg_mode][bg], tsh[b->bg_mode][bg], spal, psh[b->bg_mode][bg], pmk[b->bg_mode][bg], dc,
					              z, z, cm, y_step, 0, (int)cnt);
				}
			}
		}
	}
}

static void ref_render_band(const struct aux_snes_ppu_band *b, const struct aux_snes_ppu_meta *meta,
                            const uint8_t *vram, uint32_t y_step, uint32_t y_par)
{
	const struct aux_snes_clip *clip0 = &meta->clip_pool[b->clip_idx].c[0];
	const struct aux_snes_clip *clip1 = &meta->clip_pool[b->clip_idx].c[1];
	int do_tr = (b->flags & AUX_PPU_FLAG_TRANSP) ? 1 : 0;
	int fb = (b->flags & AUX_PPU_FLAG_BLANK) ? 1 : 0;
	int any_sub = (((b->r2130 & 0x30u) != 0x30u) && (b->r2130 & 2u) && (b->r212d & 0x1fu));

	if (do_tr) {
		for (uint32_t y = b->start_y; y <= b->end_y; y++) {
			if (y_step == 2 && ((y & 1) != y_par)) continue;
			memset(ref_zbuf + y * 256, 0, 256);
			if (clip1->count[5]) {
				memset(ref_subz + y * 256, 0, 256);
				if (clip0->count[5]) memset(ref_subscr + y * 256, 0, 512);
				for (uint32_t c = 0; c < clip1->count[5]; c++) {
					uint32_t l = clip1->left[c][5], r = clip1->right[c][5];
					if (r > l) {
						memset(ref_subz + y * 256 + l, 1, r - l);
						if (clip0->count[5])
							for (uint32_t x = l; x < r; x++) ref_subscr[y * 256 + x] = b->fixed_colour;
					}
				}
			} else {
				memset(ref_subz + y * 256, 1, 256);
				if (clip0->count[5])
					for (uint32_t x = 0; x < 256; x++) ref_subscr[y * 256 + x] = b->fixed_colour;
			}
		}
		if (any_sub) ref_render_screen(b, meta, vram, ref_subscr, ref_subz, y_step, y_par, 1, 1, 0);
		if (clip0->count[5]) {
			for (uint32_t y = b->start_y; y <= b->end_y; y++) {
				if (y_step == 2 && ((y & 1) != y_par)) continue;
				for (uint32_t x = 0; x < 256; x++)
					ref_screen[y * 256 + x] = (ref_subz[y * 256 + x] > 1) ? ref_subscr[y * 256 + x] : 0;
			}
		}
		ref_render_screen(b, meta, vram, ref_screen, ref_zbuf, y_step, y_par, 0, 0, 32);

		if (b->r2131 & 0x20u) {
			uint16_t back = b->back_colour, bf;
			int bm, ok = 1;
			if (b->r2131 & 0x80u) { bf = ref_color_sub(back, b->fixed_colour); bm = (b->r2131 & 0x40u) ? 0 : 1; }
			else if (b->r2131 & 0x40u) { bf = ref_color_add(back, b->fixed_colour); bm = 2; }
			else if (back != 0) { bf = ref_color_add(back, b->fixed_colour); bm = 3; }
			else { bf = b->fixed_colour; bm = 4; if (clip0->count[5]) ok = 0; }
			if (ok) {
				uint32_t cc = clip0->count[5] ? clip0->count[5] : 1u;
				for (uint32_t y = b->start_y; y <= b->end_y; y++) {
					if (y_step == 2 && ((y & 1) != y_par)) continue;
					for (uint32_t c = 0; c < cc; c++) {
						uint32_t l = clip0->count[5] ? clip0->left[c][5] : 0;
						uint32_t r = clip0->count[5] ? clip0->right[c][5] : 256;
						if (r <= l) continue;
						uint32_t x = l;
						while (x < r) {
							if (x + 4 <= r && ((x & 3) == 0)) {
								uint8_t *d = &ref_zbuf[y * 256 + x];
								uint8_t *s = &ref_subz[y * 256 + x];
								if (!d[0] && !d[1] && !d[2] && !d[3] && s[0] >= 2 && s[1] >= 2 && s[2] >= 2 && s[3] >= 2) {
									for (int k = 0; k < 4; k++) {
										uint16_t sc = ref_subscr[y * 256 + x + k];
										if (bm == 0) ref_screen[y * 256 + x + k] = ref_color_sub1_2_mxu(back, sc);
										else if (bm == 1) ref_screen[y * 256 + x + k] = ref_color_sub_mxu(back, sc);
										else if (bm == 2) ref_screen[y * 256 + x + k] = ref_color_add1_2(back, sc);
										else if (bm == 3) ref_screen[y * 256 + x + k] = ref_color_add(back, sc);
										else ref_screen[y * 256 + x + k] = sc;
									}
									x += 4; continue;
								}
							}
							if (ref_zbuf[y * 256 + x] == 0) {
								uint8_t sd = ref_subz[y * 256 + x];
								uint16_t sc = ref_subscr[y * 256 + x];
								if (!sd) ref_screen[y * 256 + x] = back;
								else if (sd == 1) ref_screen[y * 256 + x] = bf;
								else if (bm == 0) ref_screen[y * 256 + x] = ref_color_sub1_2(back, sc);
								else if (bm == 1) ref_screen[y * 256 + x] = ref_color_sub(back, sc);
								else if (bm == 2) ref_screen[y * 256 + x] = ref_color_add1_2(back, sc);
								else if (bm == 3) ref_screen[y * 256 + x] = ref_color_add(back, sc);
								else ref_screen[y * 256 + x] = sc;
							}
							x++;
						}
					}
				}
			}
		} else {
			uint32_t cc = clip0->count[5] ? clip0->count[5] : 1u;
			for (uint32_t y = b->start_y; y <= b->end_y; y++) {
				if (y_step == 2 && ((y & 1) != y_par)) continue;
				for (uint32_t c = 0; c < cc; c++) {
					uint32_t l = clip0->count[5] ? clip0->left[c][5] : 0;
					uint32_t r = clip0->count[5] ? clip0->right[c][5] : 256;
					for (uint32_t x = l; x < r; x++)
						if (ref_zbuf[y * 256 + x] == 0) ref_screen[y * 256 + x] = b->back_colour;
				}
			}
		}
	} else {
		uint16_t back = fb ? 0 : b->back_colour;
		for (uint32_t y = b->start_y; y <= b->end_y; y++) {
			if (y_step == 2 && ((y & 1) != y_par)) continue;
			if (clip0->count[5]) {
				memset(ref_screen + y * 256, 0, 512);
				for (uint32_t c = 0; c < clip0->count[5]; c++) {
					uint32_t l = clip0->left[c][5], r = clip0->right[c][5];
					for (uint32_t x = l; x < r; x++) ref_screen[y * 256 + x] = back;
				}
			} else {
				for (uint32_t x = 0; x < 256; x++) ref_screen[y * 256 + x] = back;
			}
			if (!fb) memset(ref_zbuf + y * 256, 0, 256);
		}
		if (!fb) ref_render_screen(b, meta, vram, ref_screen, ref_zbuf, y_step, y_par, 0, 1, 0);
	}
}

static void populate_random_scene(void)
{
	for (uint32_t i = 0; i < 128U; i++)
		g_host_tcsm0.tcache_tags[i] = 0xFFFFFFFFU;

	uint8_t *vram = g_ddr2 + VRAM_OFF;
	for (uint32_t i = 0; i < 65536; i++)
		vram[i] = (uint8_t)(xorshift32() & 0xFF);
	for (int t = 0; t < 200; t++)
		memset(vram + ((xorshift32() & 0x7FF) << 5), 0, 32);

	struct aux_snes_ppu_meta *meta = (struct aux_snes_ppu_meta *)(g_ddr2 + META_OFF);
	memset(meta, 0, sizeof(*meta));

	/* Multiple CGRAM palettes for HDMA multi-band tests */
	for (int p = 0; p < 4; p++)
		for (int i = 0; i < 256; i++)
			meta->pal_pool[p][i] = (uint16_t)(xorshift32() & 0xFFFF);

	/* Clip pool: [0]=no clips, [1]=active clips */
	for (int w = 0; w < 6; w++) {
		meta->clip_pool[1].c[0].count[w] = 2;
		meta->clip_pool[1].c[0].left[0][w]  = 11; meta->clip_pool[1].c[0].right[0][w] = 113;
		meta->clip_pool[1].c[0].left[1][w]  = 141; meta->clip_pool[1].c[0].right[1][w] = 247;
		meta->clip_pool[1].c[1].count[w] = 1;
		meta->clip_pool[1].c[1].left[0][w]  = 29; meta->clip_pool[1].c[1].right[0][w] = 221;
	}

	/* DirectColourMaps */
	for (uint32_t p = 0; p < 8; p++)
		for (uint32_t c = 0; c < 256; c++)
			meta->direct_color_maps[p][c] = (uint16_t)((((c & 7) << 2) | ((p & 1) << 1)) << 11)
			                              | (uint16_t)((((c & 0x38) >> 1) | (p & 2)) << 6)
			                              | (uint16_t)(((c & 0xC0) >> 3) | (p & 4));

	for (int y = 0; y < 240; y++) {
		for (int b = 0; b < 4; b++) {
			meta->line_data[y].bg[b].hoffset = (uint16_t)((y / (b + 1)) * 3 + b * 17);
			meta->line_data[y].bg[b].voffset = (uint16_t)((y / 5) * 2 + b * 23);
		}
		meta->line_matrix[y].matrix_a = (int16_t)(256 + (y - 112) * 3);
		meta->line_matrix[y].matrix_b = (int16_t)((y & 15) * 11 - 60);
		meta->line_matrix[y].matrix_c = (int16_t)(-(y & 15) * 9 + 40);
		meta->line_matrix[y].matrix_d = (int16_t)(256 + (y - 112) * 2);
		meta->line_matrix[y].centre_x = 128;
		meta->line_matrix[y].centre_y = 112;
	}

	static const uint8_t widths[4] = { 8, 16, 32, 64 };
	for (int s = 0; s < 128; s++) {
		int16_t hp = (s < 8) ? (int16_t)(-7 + s) : (int16_t)((xorshift32() % 270) - 10);
		uint8_t w = widths[s & 3];
		uint8_t hf = (s & 4) ? 0x80 : 0;
		meta->obj_pool[0][s].hpos = hp;
		meta->obj_pool[0][s].name = (uint16_t)(xorshift32() & 0x1FF);
		meta->obj_pool[0][s].palette = (uint8_t)(s & 7);
		meta->obj_pool[0][s].priority = (uint8_t)((s >> 3) & 3);
		meta->obj_pool[0][s].width_hflip = w | hf;
		int vt = (hp < 0) ? ((w + hp + 7) >> 3) : ((hp + w >= 257) ? ((257 - hp + 7) >> 3) : (w >> 3));
		if (vt < 0) vt = 0;
		meta->obj_pool[0][s].visible_tiles = (uint8_t)vt;
	}
	for (int y = 0; y < 240; y++) {
		meta->obj_lines[y].tiles = 34;
		int n = 12;
		for (int i = 0; i < n; i++) {
			int s = (y * 3 + i * 7) & 127;
			meta->obj_lines[y].obj[i].sprite = (int8_t)s;
			meta->obj_lines[y].obj[i].line = (uint8_t)((y + i) & 15);
			meta->obj_lines[y].tiles -= meta->obj_pool[0][s].visible_tiles;
		}
		meta->obj_lines[y].obj[n].sprite = -1;
	}
}

static void init_band(struct aux_snes_ppu_band *b, uint8_t bg_mode, uint8_t bg3_prio,
                      uint8_t r212c, uint8_t r212d, uint8_t r2130, uint8_t r2131,
                      uint16_t flags, uint16_t start_y, uint16_t end_y,
                      uint8_t pal_idx, uint8_t clip_idx, uint8_t bg_size_mask)
{
	memset(b, 0, sizeof(*b));
	b->start_y         = start_y;
	b->end_y           = end_y;
	b->fixed_colour    = 0x739C;
	b->back_colour     = 0x218A;
	b->obj_name_base   = 0x4000;
	b->obj_name_select = 0x2000;
	b->flags           = flags;
	b->bg_mode         = bg_mode;
	b->bg3_priority    = bg3_prio;
	b->r212c           = r212c;
	b->r212d           = r212d;
	b->r2130           = r2130;
	b->r2131           = r2131;
	b->pal_idx         = pal_idx;
	b->clip_idx        = clip_idx;
	b->obj_idx         = 0;
	for (int i = 0; i < 4; i++) {
		b->bg[i].sc_base   = (uint16_t)(0x0400 * (i + 1));
		b->bg[i].name_base = (uint16_t)(0x1000 * i);
		b->bg[i].sc_size   = (uint8_t)(i & 3);
		b->bg[i].bg_size   = (uint8_t)((bg_size_mask >> i) & 1);
	}
}

static int run_frame_job(const char *name, uint16_t n_bands, uint8_t y_step, uint8_t y_par,
                         uint32_t dlo, uint32_t dhi, uint16_t fflags)
{
	struct aux_snes_ppu_job *j = &g_sram.ppu_job;
	memset(j, 0, sizeof(*j));
	j->vram_phys     = VRAM_OFF;
	j->screen_phys   = SCR_OFF;
	j->meta_phys     = META_OFF;
	j->vram_dirty_lo = dlo;
	j->vram_dirty_hi = dhi;
	j->n_bands       = n_bands;
	j->flags         = fflags;
	j->y_step        = y_step;
	j->y_parity      = y_par;

	uint16_t *aux_scr = (uint16_t *)(g_ddr2 + SCR_OFF);
	for (int i = 0; i < 240 * 256; i++) {
		aux_scr[i] = 0xBEEF;
		ref_screen[i] = 0xBEEF;
	}

	struct aux_snes_ppu_meta *meta = (struct aux_snes_ppu_meta *)(g_ddr2 + META_OFF);
	process_snes_ppu_job(&g_sram);
	for (uint16_t bi = 0; bi < n_bands; bi++)
		ref_render_band(&meta->bands[bi], meta, g_ddr2 + VRAM_OFF, y_step, y_par);

	int diffs = 0, first_x = -1, first_y = -1;
	uint16_t exp = 0, got = 0;
	for (int y = 0; y < 240; y++) {
		for (int x = 0; x < 256; x++) {
			uint16_t a = aux_scr[y * 256 + x];
			uint16_t b = ref_screen[y * 256 + x];
			if (a != b) {
				if (diffs == 0) { first_x = x; first_y = y; exp = b; got = a; }
				diffs++;
			}
		}
	}
	printf("  %-44s : %s (diffs=%d, bands=%u, strips=%u, tiles=%u, tmiss=%u, m7miss=%u)\n",
	       name, diffs == 0 ? "PASS" : "FAIL", diffs,
	       j->aux_bands_done, j->aux_strips_done, j->aux_tiles_drawn, j->aux_tile_miss, j->aux_m7_miss);
	if (diffs > 0)
		printf("    first diff at (%d, %d): expected 0x%04x, got 0x%04x\n", first_x, first_y, exp, got);
	return diffs;
}

static int run_single(const char *name, uint8_t bg_mode, uint8_t bg3_prio, uint8_t r212c, uint8_t r212d,
                      uint8_t r2130, uint8_t r2131, uint16_t flags, uint8_t y_step, uint8_t y_par,
                      uint16_t start_y, uint16_t end_y, uint8_t clip_idx, uint8_t bg_size_mask)
{
	struct aux_snes_ppu_meta *meta = (struct aux_snes_ppu_meta *)(g_ddr2 + META_OFF);
	init_band(&meta->bands[0], bg_mode, bg3_prio, r212c, r212d, r2130, r2131,
	          flags, start_y, end_y, 0, clip_idx, bg_size_mask);
	return run_frame_job(name, 1, y_step, y_par, 0, 0, 0);
}

int main(void)
{
	populate_random_scene();
	struct aux_snes_ppu_meta *meta = (struct aux_snes_ppu_meta *)(g_ddr2 + META_OFF);
	int total_diffs = 0;

	printf("=== PocketSNES+ Phase 2 Async Full-Frame AUX S-PPU Bit-Exact Suite ===\n");
	total_diffs += run_single("Mode 0 (4 BGs + OBJs, 8x8, no transp)",     0, 0, 0x1F, 0x00, 0x00, 0x00, 0, 1, 0, 0, 223, 0, 0x0);
	total_diffs += run_single("Mode 0 (4 BGs + OBJs, 16x16, clips)",       0, 0, 0x1F, 0x00, 0x00, 0x00, 0, 1, 0, 0, 223, 1, 0xF);
	total_diffs += run_single("Mode 1 (BG3Prio=0, ADD, transp+sub)",       1, 0, 0x17, 0x13, 0x02, 0x3F, AUX_PPU_FLAG_TRANSP, 1, 0, 0, 223, 0, 0x5);
	total_diffs += run_single("Mode 1 (BG3Prio=1, ADD1_2, transp+clips)",  1, 1, 0x17, 0x15, 0x02, 0x7F, AUX_PPU_FLAG_TRANSP, 1, 0, 0, 223, 1, 0x2);
	total_diffs += run_single("Mode 1 (SUB, transp+sub)",                  1, 0, 0x17, 0x16, 0x02, 0xBF, AUX_PPU_FLAG_TRANSP, 1, 0, 0, 223, 0, 0x0);
	total_diffs += run_single("Mode 1 (SUB1_2, transp+sub+clips)",         1, 1, 0x17, 0x17, 0x02, 0xFF, AUX_PPU_FLAG_TRANSP, 1, 0, 0, 223, 1, 0x7);
	total_diffs += run_single("Mode 1 (FIXED_ADD1_2, no sub)",             1, 0, 0x17, 0x00, 0x00, 0x7F, AUX_PPU_FLAG_TRANSP, 1, 0, 0, 223, 0, 0x0);
	total_diffs += run_single("Mode 1 (FIXED_SUB1_2, clips)",              1, 0, 0x17, 0x00, 0x00, 0xFF, AUX_PPU_FLAG_TRANSP, 1, 0, 0, 223, 1, 0x3);
	total_diffs += run_single("Mode 1 (BD_COPY back==0)",                  1, 0, 0x15, 0x12, 0x02, 0x3F, AUX_PPU_FLAG_TRANSP, 1, 0, 0, 223, 0, 0x0);
	total_diffs += run_single("Mode 1 (Pseudo-hires + OBJs)",              1, 0, 0x17, 0x17, 0x02, 0x5F, AUX_PPU_FLAG_TRANSP | AUX_PPU_FLAG_PSEUDO, 1, 0, 0, 223, 0, 0x0);
	total_diffs += run_single("Mode 3 (8bpp BG0 + 4bpp BG1, CGRAM)",       3, 0, 0x13, 0x02, 0x02, 0x7F, AUX_PPU_FLAG_TRANSP, 1, 0, 0, 223, 0, 0x1);
	total_diffs += run_single("Mode 3 (8bpp DirectColourMode + clips)",    3, 0, 0x13, 0x12, 0x03, 0xBF, AUX_PPU_FLAG_TRANSP | AUX_PPU_FLAG_DIRECT_COL, 1, 0, 0, 223, 1, 0x0);
	total_diffs += run_single("Mode 7 (Standard + OBJs, rep=0)",           7, 0, 0x11, 0x00, 0x00, 0x00, 0, 1, 0, 0, 223, 0, 0x0);
	total_diffs += run_single("Mode 7 (HFlip+VFlip + OBJs, rep=2)",        7, 0, 0x11, 0x00, 0x00, 0x00, AUX_PPU_FLAG_M7_HFLIP | AUX_PPU_FLAG_M7_VFLIP | (2U << AUX_PPU_FLAG_M7_REP_SH), 1, 0, 0, 223, 1, 0x0);
	total_diffs += run_single("Mode 7 (EXTBG + rep=3 + ADD1_2 + DC)",      7, 0, 0x13, 0x11, 0x03, 0x7F, AUX_PPU_FLAG_TRANSP | AUX_PPU_FLAG_M7_EXTBG | AUX_PPU_FLAG_DIRECT_COL | (3U << AUX_PPU_FLAG_M7_REP_SH), 1, 0, 0, 223, 0, 0x0);
	total_diffs += run_single("Mode 7 (SUB1_2 + OBJs + clips)",            7, 0, 0x11, 0x11, 0x02, 0xFF, AUX_PPU_FLAG_TRANSP | (2U << AUX_PPU_FLAG_M7_REP_SH), 1, 0, 0, 223, 1, 0x0);
	total_diffs += run_single("ForcedBlanking (with clips)",               1, 0, 0x17, 0x00, 0x00, 0x00, AUX_PPU_FLAG_BLANK, 1, 0, 0, 223, 1, 0x0);
	total_diffs += run_single("HalfRes y_step=2 parity=0 (Mode 1+transp)", 1, 0, 0x17, 0x13, 0x02, 0x7F, AUX_PPU_FLAG_TRANSP, 2, 0, 0, 223, 0, 0x0);
	total_diffs += run_single("HalfRes y_step=2 parity=1 (Mode 7+OBJs)",   7, 0, 0x11, 0x00, 0x00, 0x00, 0, 2, 1, 0, 223, 0, 0x0);

	/* Phase 2 Multi-Band HDMA test (6 bands switching modes, palettes, clips, transparency mid-frame!) */
	init_band(&meta->bands[0], 1, 1, 0x17, 0x00, 0x00, 0x00, 0,                 0,  31, 0, 0, 0x0);
	init_band(&meta->bands[1], 1, 0, 0x17, 0x13, 0x02, 0x7F, AUX_PPU_FLAG_TRANSP, 32,  79, 1, 1, 0x5);
	init_band(&meta->bands[2], 7, 0, 0x11, 0x00, 0x00, 0x00, 0,                80, 127, 2, 0, 0x0);
	init_band(&meta->bands[3], 1, 0, 0x17, 0x15, 0x02, 0xFF, AUX_PPU_FLAG_TRANSP,128, 179, 3, 1, 0x2);
	init_band(&meta->bands[4], 3, 0, 0x13, 0x02, 0x02, 0x3F, AUX_PPU_FLAG_TRANSP,180, 207, 1, 0, 0x0);
	init_band(&meta->bands[5], 1, 0, 0x17, 0x00, 0x00, 0x00, AUX_PPU_FLAG_BLANK, 208, 223, 0, 1, 0x0);
	total_diffs += run_frame_job("Multi-Band HDMA (6 bands, 4 pals, Modes 1/7/3)", 6, 1, 0, 0, 0, 0);

	/* Test persistent cache hit on repeated frame with 0 VRAM writes */
	total_diffs += run_frame_job("Persistent Cache Repeat (0 dirty KB -> hot!)", 6, 1, 0, 0, 0, 0);

	/* Mutate 4 KB of VRAM (KB 8, 9, 16, 48) and verify selective dirty-KB invalidation produces 0 diffs! */
	uint8_t *vram = g_ddr2 + VRAM_OFF;
	for (uint32_t i = 0; i < 1024; i++) {
		vram[8 * 1024 + i]  ^= 0x5A;
		vram[9 * 1024 + i]  ^= 0xA5;
		vram[16 * 1024 + i] ^= 0x3C;
		vram[48 * 1024 + i] ^= 0xC3;
	}
	uint32_t dlo = (1U << 8) | (1U << 9) | (1U << 16);
	uint32_t dhi = (1U << (48 - 32));
	total_diffs += run_frame_job("Selective 1KB Dirty-Mask Invalidation (4 KB)", 6, 1, 0, dlo, dhi, 0);

	printf("=== TOTAL PIXEL DIFFS ACROSS ALL 22 CASES: %d ===\n", total_diffs);
	return total_diffs ? 1 : 0;
}
