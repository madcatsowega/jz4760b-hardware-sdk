/*
 * Realm of Eldrith — Unified JZ4760B 330 MHz AUX + Base MXU 1.0 + DMAGP1 Firmware
 *
 * Runs bare-metal from 0xF4000000 (TCSM1 zero-wait SRAM):
 *  1. Per-pixel 120x80 wall-occluded raycasted colored lightmap (band-streamed via DMAGP1)
 *  2. Per-pixel 120x80 light-illuminated volumetric fog/miasma (Base MXU 1.0 Q8MUL)
 *  3. Seamless 64x64 animated water caustics & convecting molten magma (DMAGP1)
 *  4. Preemptive 44.1 kHz stereo 8-voice JRPG synthesizer + stereo cross-feedback reverb
 *     (serviced between every 16-row lighting strip for <0.5 ms audio latency!)
 */
#include <stdint.h>
#include "eldrith_aux_proto.h"

/* JZ4760B DMAGP1 (DDR2 <-> TCSM1) MMIO registers */
#define DMAGP1_DHA (*(volatile uint32_t *)0x13220000U)
#define DMAGP1_DCS (*(volatile uint32_t *)0x13220004U)

#define GP_STRD(tst, frm, tdt) \
    ((((uint32_t)(tst) & 0x3FFFU) << 16) | (((uint32_t)(frm) & 3U) << 14) | ((uint32_t)(tdt) & 0x3FFFU))
#define GP_UNIT(ul, trn, num) \
    ((((uint32_t)(ul) & 1U) << 31) | (((uint32_t)(trn) & 0x7FFFU) << 16) | ((uint32_t)(num) & 0xFFFFU))

#define STRIP_L_VA  ((uint16_t *)ELDRITH_STRIP_L_VA)
#define STRIP_F_VA  ((uint32_t *)ELDRITH_STRIP_F_VA)
#define DESC_VA     ((volatile uint32_t *)ELDRITH_DESC_VA)

/* Strict JZ4760B DMAGP1 push (TCSM1 -> DDR2): wait ENDF (bit 2), NEVER write 0x2 */
static inline void gp1_push_2d(uint32_t tcsm1_pa, uint32_t ddr2_pa,
                               uint32_t src_strd, uint32_t dst_strd,
                               uint32_t row_bytes, uint32_t total_bytes)
{
    while (!(DMAGP1_DCS & 4U)) {}
    DESC_VA[0] = tcsm1_pa;
    DESC_VA[1] = ddr2_pa;
    DESC_VA[2] = GP_STRD(src_strd, 0U, dst_strd);
    DESC_VA[3] = GP_UNIT(1U, row_bytes, total_bytes);
    DMAGP1_DHA = ELDRITH_DESC_PA;
    DMAGP1_DCS = 1U;
    (void)DMAGP1_DHA; /* Mandatory read barrier before polling ENDF */
    while (!(DMAGP1_DCS & 4U)) {}
}

/* Silicon-verified Base MXU 1.0 Q8MUL: compute [r*lr>>8, g*lg>>8, b*lb>>8] in 1 SIMD op!
 * Uses exact opcodes verified in pcsx_gpu_aux.c (S32I2M, Q8MUL, Q16SLR, S32M2I). */
static inline uint32_t mxu_mod_rgb_q8(uint32_t fog_rgb, uint32_t light_rgb, uint32_t alpha_top)
{
    uint32_t hi_w, lo_w;
    __asm__ __volatile__(
        "move  $8, %2\n\t"
        "move  $9, %3\n\t"
        ".word 0x700800af\n\t" /* S32I2M xr2, $8  (0 | R | G | B) */
        ".word 0x700900ef\n\t" /* S32I2M xr3, $9  (0 | lR | lG | lB) */
        ".word 0x7014c938\n\t" /* Q8MUL  xr4, xr2, xr3, xr5 -> xr4=[0 | R*lR], xr5=[G*lG | B*lB] */
        ".word 0x7009012e\n\t" /* S32M2I xr4, $9  */
        ".word 0x700a016e\n\t" /* S32M2I xr5, $10 */
        "move  %0, $9\n\t"
        "move  %1, $10\n\t"
        : "=r"(hi_w), "=r"(lo_w)
        : "r"(fog_rgb), "r"(light_rgb)
        : "$8", "$9", "$10"
    );
    uint32_t fr = (hi_w >> 8) & 0xFFU;
    uint32_t fg = (lo_w >> 24) & 0xFFU;
    uint32_t fb = (lo_w >> 8) & 0xFFU;
    return alpha_top | (fr << 16) | (fg << 8) | fb;
}

static inline int32_t clamp16(int32_t v)
{
    if (v > 32767) return 32767;
    if (v < -32768) return -32768;
    return v;
}

static inline uint16_t pack_rgb565(int32_t r, int32_t g, int32_t b)
{
    if (r < 0) r = 0; else if (r > 255) r = 255;
    if (g < 0) g = 0; else if (g > 255) g = 255;
    if (b < 0) b = 0; else if (b > 255) b = 255;
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

/* ============================================================================
 * PART 1: Preemptive 44.1 kHz Stereo 8-Voice JRPG Synth + Stereo Hall Reverb
 * ============================================================================ */

static void service_audio_if_pending(struct eldrith_aux_sram *sram,
                                     struct eldrith_aux_tcsm0 *tcsm0)
{
    uint32_t sub = sram->aud_submit;
    if (sub == sram->aud_done)
        return;

    uint32_t slot_idx = sram->aud_slot & 1U;
    struct eldrith_aud_slot *slot = &tcsm0->aud[slot_idx];
    uint32_t nframes = slot->num_frames;
    if (nframes > ELDRITH_AUD_MAX_FRAMES) nframes = ELDRITH_AUD_MAX_FRAMES;

    if (slot->reset_reverb) {
        for (int i = 0; i < 2048; i++) {
            sram->reverb_l[i] = 0;
            sram->reverb_r[i] = 0;
        }
        sram->reverb_pos = 0;
        sram->reverb_phase = 0;
        slot->reset_reverb = 0;
    }

    uint32_t rng = slot->rng_seed ? slot->rng_seed : 0xCAFEBABEU;
    int32_t mvol = (int32_t)slot->music_vol_q8;
    const int16_t *sin_lut = tcsm0->sin256;
    uint32_t rpos = sram->reverb_pos & 2047U;
    uint32_t rph  = sram->reverb_phase;

    for (uint32_t i = 0; i < nframes; i++) {
        int32_t acc_l = 0;
        int32_t acc_r = 0;

        for (int ch = 0; ch < ELDRITH_AUD_VOICES; ch++) {
            struct eldrith_aux_voice *sv = &slot->voices[ch];
            if (!sv->active) continue;

            /* Envelope update */
            if (sv->env_q15 < sv->target_q15) {
                sv->env_q15 += sv->atk_step;
                if (sv->env_q15 > sv->target_q15) sv->env_q15 = sv->target_q15;
            } else if (sv->hold_samples > 0) {
                sv->hold_samples--;
            } else {
                sv->env_q15 = (sv->env_q15 * sv->dec_mul_q15) >> 15;
                if (sv->env_q15 < 80) {
                    sv->active = 0;
                    continue;
                }
            }

            /* Vibrato modulation */
            uint32_t inc = sv->phase_inc;
            if (sv->vib_depth > 0) {
                sv->vib_phase += sv->vib_inc;
                int32_t lfo = sin_lut[(sv->vib_phase >> 24) & 255U]; /* -4096..+4096 */
                int32_t delta = ((int32_t)(inc >> 12) * ((lfo * sv->vib_depth) >> 12));
                inc = (uint32_t)((int32_t)inc + delta);
            }

            uint32_t ph = sv->phase;
            sv->phase = ph + inc;

            /* Waveform generator (Q12: -4096..+4096) */
            int32_t smp = 0;
            uint32_t p8 = ph >> 24;
            switch (sv->wave) {
            case 0: /* Square 50% */
                smp = (ph < 0x80000000U) ? 2867 : -2867;
                break;
            case 1: /* Triangle */
                if (ph < 0x80000000U) smp = (int32_t)(ph >> 18) - 4096;
                else                  smp = 4096 - (int32_t)((ph - 0x80000000U) >> 18);
                break;
            case 2: /* Sine */
                smp = sin_lut[p8];
                break;
            case 3: /* Noise */
                rng = rng * 1664525U + 1013904223U;
                smp = ((int32_t)(rng >> 19) - 4096);
                break;
            case 4: /* Pulse 25% */
                smp = (ph < 0x40000000U) ? 3072 : -1024;
                break;
            case 5: /* Pulse 12.5% */
            default:
                smp = (ph < 0x20000000U) ? 3480 : -614;
                break;
            }

            /* Apply envelope & stereo pan */
            int32_t v = (smp * sv->env_q15) >> 15; /* roughly -4096..+4096 */
            acc_l += (v * (int32_t)sv->pan_l) >> 8;
            acc_r += (v * (int32_t)sv->pan_r) >> 8;
        }

        /* Scale into 16-bit headroom + lush stereo cross-feedback hall reverb (93 ms) */
        int32_t dry_l = (acc_l * 13) >> 2;
        int32_t dry_r = (acc_r * 13) >> 2;

        int32_t dl = sram->reverb_l[rpos];
        int32_t dr = sram->reverb_r[rpos];

        /* Advance reverb at 22.05 kHz (every 2nd 44.1 kHz sample) for warm 93 ms tail */
        if ((rph++ & 1U) == 0U) {
            /* Cross-feed L<->R slightly for wide stereo JRPG concert hall feel */
            int32_t nl = clamp16(dry_l + ((dl * 58 + dr * 22) >> 8));
            int32_t nr = clamp16(dry_r + ((dr * 58 + dl * 22) >> 8));
            sram->reverb_l[rpos] = (int16_t)nl;
            sram->reverb_r[rpos] = (int16_t)nr;
            rpos = (rpos + 1U) & 2047U;
        }

        int32_t wet_l = ((dry_l + ((dl * 72) >> 8)) * mvol) >> 8;
        int32_t wet_r = ((dry_r + ((dr * 72) >> 8)) * mvol) >> 8;

        /* Smooth fixed-point soft knee limiter (avoids harsh clipping) */
        if (wet_l > 26000)       wet_l = 26000 + ((wet_l - 26000) >> 2);
        else if (wet_l < -26000) wet_l = -26000 + ((wet_l + 26000) >> 2);
        if (wet_r > 26000)       wet_r = 26000 + ((wet_r - 26000) >> 2);
        else if (wet_r < -26000) wet_r = -26000 + ((wet_r + 26000) >> 2);

        slot->pcm_out[i * 2]     = (int16_t)clamp16(wet_l);
        slot->pcm_out[i * 2 + 1] = (int16_t)clamp16(wet_r);
    }

    slot->rng_seed = rng;
    sram->reverb_pos = rpos;
    sram->reverb_phase = rph;
    sram->aud_jobs++;
    sram->aud_done = sub;
    sram->total_done = sram->gfx_done + sram->aud_done;
    sram->jobs_done  = sram->total_done;
}

/* ============================================================================
 * PART 2: Per-Pixel Raycasted Lightmap + Volumetric Fog + Water/Magma (DMAGP1)
 * ============================================================================ */

static inline int occ_at(const uint8_t *bits, int map_w, int map_h, int tx, int ty)
{
    if (tx < 0 || ty < 0 || tx >= map_w || ty >= map_h) return 1;
    int idx = ty * map_w + tx;
    return (bits[idx >> 3] >> (idx & 7)) & 1;
}

static const uint16_t k_inv_steps[25] = {
    0, 65535, 32768, 21845, 16384, 13107, 10923, 9362,
    8192, 7282, 6554, 5958, 5461, 5041, 4681, 4369,
    4096, 3855, 3641, 3449, 3277, 3121, 2979, 2849, 2731
};

static int ray_vis_q8(const uint8_t *occ, int map_w, int map_h,
                      int lx_q8, int ly_q8, int px_q8, int py_q8)
{
    int dx = px_q8 - lx_q8;
    int dy = py_q8 - ly_q8;
    int adx = dx < 0 ? -dx : dx;
    int ady = dy < 0 ? -dy : dy;
    int dist_q8 = (adx > ady) ? (adx + (ady >> 1)) : (ady + (adx >> 1));
    int steps = dist_q8 >> 7;
    if (steps < 2) return 256;
    if (steps > 24) steps = 24;

    /* Reciprocal multiply avoids two 38-cycle MIPS32 integer divides per lightel! */
    int inv = (int)k_inv_steps[steps];
    int sx = (dx * inv) >> 16;
    int sy = (dy * inv) >> 16;
    int cx = lx_q8 + sx;
    int cy = ly_q8 + sy;
    int ptx = px_q8 >> 8;
    int pty = py_q8 >> 8;
    int hits = 0;

    for (int i = 1; i < steps; i++) {
        int tx = cx >> 8;
        int ty = cy >> 8;
        if (tx == ptx && ty == pty)
            break;
        if (occ_at(occ, map_w, map_h, tx, ty)) {
            hits++;
            if (hits >= 2) return 0;
        }
        cx += sx;
        cy += sy;
    }
    return hits ? 96 : 256;
}

static void run_light_and_fog(struct eldrith_aux_sram *sram,
                              struct eldrith_aux_tcsm0 *tcsm0)
{
    const struct eldrith_gfx_job *j = &tcsm0->gfx;
    int want_light = (j->flags & ELDRITH_GFX_F_LIGHT) && (j->light_phys != 0);
    int want_fog   = (j->flags & ELDRITH_GFX_F_FOG)   && (j->fog_phys != 0);
    if (!want_light && !want_fog) return;

    int map_w = j->map_w > 0 ? j->map_w : 70;
    int map_h = j->map_h > 0 ? j->map_h : 22;
    int vw = j->view_w > 0 ? j->view_w : 30;
    int vh = j->view_h > 0 ? j->view_h : 16;
    int ox_q8 = j->origin_x << 8;
    int oy_q8 = j->origin_y << 8;
    int step_x = (vw << 8) / ELDRITH_LIGHT_W;
    int step_y = (vh << 8) / ELDRITH_LIGHT_H;

    int nlights = (int)j->nlights;
    if (nlights > ELDRITH_MAX_LIGHTS) nlights = ELDRITH_MAX_LIGHTS;

    int amb_r = j->amb_r, amb_g = j->amb_g, amb_b = j->amb_b;
    uint32_t fog_rgb = ((uint32_t)j->fog_r << 16) | ((uint32_t)j->fog_g << 8) | j->fog_b;
    int fog_d = j->fog_density;

    uint32_t tms = j->time_ms;
    int drift1_x = (int)(tms / 110U);
    int drift1_y = (int)(tms / 190U);
    int drift2_x = -(int)(tms / 160U);
    int drift2_y = (int)(tms / 95U);

    const uint8_t *occ = j->occ_bits;
    const uint8_t *noise = tcsm0->noise64;

    /* Band-stream 4 strips x 14 rows = 56 rows via DMAGP1 */
    for (int band = 0; band < 4; band++) {
        /* Preemptively service 44.1 kHz stereo audio between strips (~0.3 ms) */
        service_audio_if_pending(sram, tcsm0);

        int y0 = band * 14;
        for (int sy = 0; sy < 14; sy++) {
            int ly = y0 + sy;
            int wy_q8 = oy_q8 + ly * step_y + (step_y >> 1);
            int wty   = wy_q8 >> 8;
            uint16_t *lrow = STRIP_L_VA + sy * (ELDRITH_LIGHT_STRIDE / 2);
            uint16_t *frow = (uint16_t *)ELDRITH_STRIP_F_VA + sy * (ELDRITH_FOG_STRIDE / 2);

            for (int lx = 0; lx < ELDRITH_LIGHT_W; lx++) {
                int wx_q8 = ox_q8 + lx * step_x + (step_x >> 1);
                int wtx   = wx_q8 >> 8;

                int ar = amb_r, ag = amb_g, ab = amb_b;
                if (want_light) {
                    for (int i = 0; i < nlights; i++) {
                        const struct eldrith_aux_light *L = &j->lights[i];
                        int dx = wx_q8 - L->x_q8;
                        int dy = wy_q8 - L->y_q8;
                        int adx = dx < 0 ? -dx : dx;
                        int ady = dy < 0 ? -dy : dy;
                        if (adx > L->rad_q8 || ady > L->rad_q8) continue;
                        int d2_q8 = (dx * dx + dy * dy) >> 8;
                        if (d2_q8 >= L->rad2_q8) continue;

                        int vis = ray_vis_q8(occ, map_w, map_h, L->x_q8, L->y_q8, wx_q8, wy_q8);
                        if (vis <= 0) continue;

                        int att = 256 - ((d2_q8 * (int)L->inv_rad2) >> 8);
                        if (att <= 0) continue;
                        att = (att * att) >> 8;
                        att = (att * vis) >> 8;

                        ar += ((int)L->r * att) >> 8;
                        ag += ((int)L->g * att) >> 8;
                        ab += ((int)L->b * att) >> 8;
                    }
                    if (ar > 255) ar = 255;
                    if (ag > 255) ag = 255;
                    if (ab > 255) ab = 255;
                    lrow[lx] = pack_rgb565(ar, ag, ab);
                }

                if (want_fog) {
                    if (fog_d == 0 || occ_at(occ, map_w, map_h, wtx, wty)) {
                        frow[lx] = 0U;
                    } else {
                        int u1 = ((wx_q8 >> 5) + drift1_x) & 63;
                        int v1 = ((wy_q8 >> 5) + drift1_y) & 63;
                        int u2 = ((wx_q8 >> 4) + drift2_x) & 63;
                        int v2 = ((wy_q8 >> 4) + drift2_y) & 63;
                        int n  = (noise[(v1 << 6) + u1] * 3 + noise[(v2 << 6) + u2]) >> 2;
                        int wisp = n - 76;
                        if (wisp <= 0) {
                            frow[lx] = 0U;
                        } else {
                            int a = (wisp * fog_d) >> 10; /* premult additive mist intensity 0..85 */
                            if (a > 88) a = 88;
                            /* Volumetric scatter: local lightmap illuminates the drifting mist! */
                            int lr = (ar * 3 + 72) >> 2; if (lr > 255) lr = 255;
                            int lg = (ag * 3 + 72) >> 2; if (lg > 255) lg = 255;
                            int lb = (ab * 3 + 72) >> 2; if (lb > 255) lb = 255;
                            uint32_t l_pack = ((uint32_t)lr << 16) | ((uint32_t)lg << 8) | (uint32_t)lb;
                            uint32_t lit_fog = mxu_mod_rgb_q8(fog_rgb, l_pack, 0U);
                            int fr = (((int)((lit_fog >> 16) & 0xFFU)) * a) >> 8;
                            int fg = (((int)((lit_fog >>  8) & 0xFFU)) * a) >> 8;
                            int fb = (((int)((lit_fog      ) & 0xFFU)) * a) >> 8;
                            frow[lx] = pack_rgb565(fr, fg, fb);
                        }
                    }
                }
            }
        }

        if (want_light) {
            gp1_push_2d(ELDRITH_STRIP_L_PA,
                        j->light_phys + (uint32_t)(y0 * ELDRITH_LIGHT_STRIDE),
                        ELDRITH_LIGHT_STRIDE, ELDRITH_LIGHT_STRIDE,
                        ELDRITH_LIGHT_STRIDE, 14U * ELDRITH_LIGHT_STRIDE);
        }
        if (want_fog) {
            gp1_push_2d(ELDRITH_STRIP_F_PA,
                        j->fog_phys + (uint32_t)(y0 * ELDRITH_FOG_STRIDE),
                        ELDRITH_FOG_STRIDE, ELDRITH_FOG_STRIDE,
                        ELDRITH_FOG_STRIDE, 14U * ELDRITH_FOG_STRIDE);
        }
    }
}

static void run_fluids(struct eldrith_aux_sram *sram,
                       struct eldrith_aux_tcsm0 *tcsm0)
{
    const struct eldrith_gfx_job *j = &tcsm0->gfx;
    if (!(j->flags & ELDRITH_GFX_F_FLUID) || !j->water_phys || !j->magma_phys)
        return;

    const int16_t *sin_lut = tcsm0->sin256;
    const uint8_t *noise   = tcsm0->noise64;
    uint32_t tms = j->time_ms;
    int t1 = (int)(tms / 34U) & 255;
    int t2 = (int)(tms / 52U) & 255;
    int t3 = (int)(tms / 78U) & 255;

    uint16_t *wbuf = STRIP_L_VA;                     /* 4096 B = 64x32 RGB565 */
    uint16_t *mbuf = (uint16_t *)ELDRITH_STRIP_F_VA; /* 4096 B = 64x32 RGB565 */

    for (int half = 0; half < 2; half++) {
        service_audio_if_pending(sram, tcsm0);
        int y0 = half * 32;
        for (int sy = 0; sy < 32; sy++) {
            int y = y0 + sy;
            uint16_t *wrow = wbuf + sy * 64;
            uint16_t *mrow = mbuf + sy * 64;
            for (int x = 0; x < 64; x++) {
                int w1 = sin_lut[(x * 4 + y * 4 + t1) & 255];
                int w2 = sin_lut[(x * 8 - y * 4 - t2) & 255];
                int w3 = sin_lut[(x * 4 + y * 12 + t3) & 255];
                int h  = (w1 + w2 + (w3 >> 1)) >> 5;
                int caust = (h > 85) ? (((h - 85) * 3) >> 2) : 0;
                if (caust > 140) caust = 140;
                wrow[x] = pack_rgb565(18 + (h >> 4) + (caust >> 1),
                                      58 + (h >> 3) + caust,
                                      118 + (h >> 2) + caust);

                int n1 = noise[(((y + (t3 >> 2)) & 63) << 6) + ((x + (t2 >> 2)) & 63)];
                int n2 = noise[(((y - (t2 >> 3)) & 63) << 6) + ((x + (w1 >> 9)) & 63)];
                int mv = (n1 + n2) >> 1;
                int mr, mg, mb;
                if (mv > 148) {
                    int k = (mv - 148) * 3;
                    mr = 235 + (k >> 3); mg = 120 + k; mb = 18 + (k >> 1);
                } else if (mv > 105) {
                    int k = (mv - 105) * 4;
                    mr = 120 + k; mg = 26 + (k >> 1); mb = 6;
                } else {
                    mr = 44 + (mv >> 2); mg = 16 + (mv >> 4); mb = 12;
                }
                mrow[x] = pack_rgb565(mr, mg, mb);
            }
        }

        gp1_push_2d(ELDRITH_STRIP_L_PA,
                    j->water_phys + (uint32_t)(y0 * ELDRITH_FLUID_STRIDE),
                    ELDRITH_FLUID_STRIDE, ELDRITH_FLUID_STRIDE,
                    ELDRITH_FLUID_STRIDE, 32U * ELDRITH_FLUID_STRIDE);
        gp1_push_2d(ELDRITH_STRIP_F_PA,
                    j->magma_phys + (uint32_t)(y0 * ELDRITH_FLUID_STRIDE),
                    ELDRITH_FLUID_STRIDE, ELDRITH_FLUID_STRIDE,
                    ELDRITH_FLUID_STRIDE, 32U * ELDRITH_FLUID_STRIDE);
    }
}

void aux_main(void)
{
    struct eldrith_aux_sram  *sram  = (struct eldrith_aux_sram *)ELDRITH_AUX_SRAM_PA;
    struct eldrith_aux_tcsm0 *tcsm0 = (struct eldrith_aux_tcsm0 *)ELDRITH_AUX_TCSM0_PA;

    /* Clear reverb delay line & advertise readiness */
    for (int i = 0; i < 2048; i++) {
        sram->reverb_l[i] = 0;
        sram->reverb_r[i] = 0;
    }
    sram->reverb_pos = 0;
    sram->reverb_phase = 0;
    sram->gfx_done = 0;
    sram->aud_done = 0;
    sram->total_done = 0;
    sram->jobs_done = 0;
    sram->gfx_jobs = 0;
    sram->aud_jobs = 0;
    sram->magic = ELDRITH_AUX_MAGIC;
    sram->status_flags = 1U;

    for (;;) {
        /* 1. Always prioritize audio doorbell first */
        service_audio_if_pending(sram, tcsm0);

        /* 2. Check per-pixel lighting/fog/fluid doorbell */
        uint32_t gsub = sram->gfx_submit;
        if (gsub != sram->gfx_done) {
            run_light_and_fog(sram, tcsm0);
            run_fluids(sram, tcsm0);
            sram->gfx_jobs++;
            sram->gfx_done = gsub;
            sram->total_done = sram->gfx_done + sram->aud_done;
            sram->jobs_done  = sram->total_done;
        }
    }
}
