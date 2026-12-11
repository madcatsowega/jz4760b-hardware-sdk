#ifndef _ELDRITH_AUX_PROTO_H_
#define _ELDRITH_AUX_PROTO_H_

#include <stdint.h>

#define ELDRITH_AUX_MAGIC     0x454C4432U /* "ELD2" */

#define ELDRITH_AUX_TCSM0_PA  0x132B0000U /* 16 KB TCSM0 */
#define ELDRITH_AUX_TCSM1_VA  0xF4000000U /* 32 KB TCSM1 (AUX VA) */
#define ELDRITH_AUX_TCSM1_PA  0x132C0000U /* 32 KB TCSM1 (DMAGP1 PA) */
#define ELDRITH_AUX_SRAM_PA   0x132D0000U /* 12 KB SRAM Bank 0 */

/* Upper 14 KB of TCSM1 reserved as DMAGP1 strip arena (18 KB code+stack below) */
#define ELDRITH_ARENA_OFF     0x4800U
#define ELDRITH_ARENA_VA      (ELDRITH_AUX_TCSM1_VA + ELDRITH_ARENA_OFF)
#define ELDRITH_ARENA_PA      (ELDRITH_AUX_TCSM1_PA + ELDRITH_ARENA_OFF)

/* Arena sub-buffers (total = 4096 + 8192 + 256 = 12,544 B <= 14,336 B!) */
#define ELDRITH_STRIP_L_VA    (ELDRITH_ARENA_VA + 0x0000U) /* 120x16 RGB565 (stride 256 = 4096 B) */
#define ELDRITH_STRIP_L_PA    (ELDRITH_ARENA_PA + 0x0000U)
#define ELDRITH_STRIP_F_VA    (ELDRITH_ARENA_VA + 0x1000U) /* 120x16 ARGB8888 (stride 512 = 8192 B) */
#define ELDRITH_STRIP_F_PA    (ELDRITH_ARENA_PA + 0x1000U)
#define ELDRITH_DESC_VA       (ELDRITH_ARENA_VA + 0x3000U) /* 16-byte DMAGP1 descriptor */
#define ELDRITH_DESC_PA       (ELDRITH_ARENA_PA + 0x3000U)

#define ELDRITH_LIGHT_W        80
#define ELDRITH_LIGHT_H        56
#define ELDRITH_LIGHT_STRIDE  192 /* >= 160 B, 64-byte aligned for GC200 AXI bursts */
#define ELDRITH_FOG_STRIDE    192 /* RGB565 pre-multiplied volumetric mist (2x less DDR2 BW!) */
#define ELDRITH_FLUID_W        64
#define ELDRITH_FLUID_H        64
#define ELDRITH_FLUID_STRIDE  128

#define ELDRITH_MAX_LIGHTS     24
#define ELDRITH_AUD_VOICES      8
#define ELDRITH_AUD_MAX_FRAMES 512 /* 512 stereo frames @ 44.1 kHz = 11.6 ms */

#define ELDRITH_GFX_F_LIGHT   (1U << 0)
#define ELDRITH_GFX_F_FOG     (1U << 1)
#define ELDRITH_GFX_F_FLUID   (1U << 2)

/* Pre-animated light descriptor in Q8.8 fixed-point */
struct eldrith_aux_light {
    int16_t  x_q8;
    int16_t  y_q8;
    int16_t  rad_q8;
    int16_t  rad2_q8;
    uint16_t inv_rad2;
    uint16_t r;
    uint16_t g;
    uint16_t b;
}; /* 16 bytes */

struct eldrith_gfx_job {
    uint32_t light_phys;
    uint32_t fog_phys;
    uint32_t water_phys;
    uint32_t magma_phys;
    uint32_t time_ms;
    uint32_t flags;
    int32_t  map_w;
    int32_t  map_h;
    int32_t  view_w;
    int32_t  view_h;
    int32_t  origin_x;
    int32_t  origin_y;
    uint8_t  amb_r, amb_g, amb_b, pad0;
    uint8_t  fog_r, fog_g, fog_b, fog_density;
    uint32_t nlights;
    struct eldrith_aux_light lights[ELDRITH_MAX_LIGHTS]; /* 384 B */
    uint8_t  occ_bits[256];                              /* 256 B (covers up to 2048 tiles) */
};

/* 8-voice fixed-point 44.1 kHz stereo JRPG synth voice state */
struct eldrith_aux_voice {
    uint32_t phase;       /* 0.32 unsigned phase accumulator */
    uint32_t phase_inc;   /* (freq / 44100.0) * 2^32 */
    uint32_t vib_phase;   /* 0.32 vibrato LFO phase */
    uint32_t vib_inc;     /* (vib_hz / 44100.0) * 2^32 */
    int32_t  env_q15;     /* 0..32767 current envelope */
    int32_t  target_q15;  /* target envelope */
    int32_t  atk_step;    /* per-sample Q15 attack delta */
    int32_t  dec_mul_q15; /* per-sample Q15 exponential decay multiplier (e.g. 32760) */
    int32_t  hold_samples;
    int16_t  vib_depth;   /* Q12 fractional pitch bend (+/-) */
    uint8_t  wave;        /* 0=sq, 1=tri, 2=sine, 3=noise, 4=p25, 5=p12 */
    uint8_t  active;
    uint8_t  pan_l;       /* 0..255 stereo left gain */
    uint8_t  pan_r;       /* 0..255 stereo right gain */
    uint16_t pad;
}; /* 44 bytes */

struct eldrith_aud_slot {
    uint32_t num_frames;     /* <= ELDRITH_AUD_MAX_FRAMES */
    uint32_t music_vol_q8;   /* 0..256 */
    uint32_t reset_reverb;
    uint32_t rng_seed;
    struct eldrith_aux_voice voices[ELDRITH_AUD_VOICES]; /* 352 B */
    int16_t  pcm_out[ELDRITH_AUD_MAX_FRAMES * 2];        /* 2048 B stereo S16 */
}; /* 2416 B */

/* Lives in 16 KB zero-wait TCSM0 (0x132B0000): ~10.3 KB <= 16,384 B */
struct eldrith_aux_tcsm0 {
    struct eldrith_gfx_job  gfx;         /* ~704 B */
    int16_t  sin256[256];                /*  512 B (Q12: -4096..+4096) */
    uint8_t  noise64[64 * 64];           /* 4096 B */
    struct eldrith_aud_slot aud[2];      /* 4832 B (2x ping-pong 512f stereo) */
};

/* Lives in 12 KB zero-wait SRAM (0x132D0000): ~8.3 KB <= 12,288 B */
struct eldrith_aux_sram {
    /* 64-byte /proc/jz_aux_stat telemetry & doorbell header (+0x04/+0x08!) */
    volatile uint32_t magic;        /* +0x00 = ELDRITH_AUX_MAGIC */
    volatile uint32_t total_submit; /* +0x04 = gfx_submit + aud_submit */
    volatile uint32_t total_done;   /* +0x08 = gfx_done + aud_done */
    volatile uint32_t jobs_done;    /* +0x0C = mirrors total_done */
    volatile uint32_t gfx_submit;   /* +0x10 */
    volatile uint32_t gfx_done;     /* +0x14 */
    volatile uint32_t aud_submit;   /* +0x18 */
    volatile uint32_t aud_done;     /* +0x1C */
    volatile uint32_t aud_slot;     /* +0x20: 0 or 1 */
    volatile uint32_t gfx_jobs;     /* +0x24 */
    volatile uint32_t aud_jobs;     /* +0x28 */
    volatile uint32_t status_flags; /* +0x2C: bit0=ready */
    volatile uint32_t pad[4];       /* +0x30..+0x3C */

    /* True stereo ping-pong hall reverb delay line (2048 stereo frames @ 22.05k equiv = 93 ms) */
    uint32_t reverb_pos;
    uint32_t reverb_phase;
    int16_t  reverb_l[2048];        /* 4096 B */
    int16_t  reverb_r[2048];        /* 4096 B */
};

#endif /* _ELDRITH_AUX_PROTO_H_ */
