#ifndef _SNES_DSP_PROTO_H_
#define _SNES_DSP_PROTO_H_

#include <stdint.h>

#define AUX_SNES_MAGIC        0x534E4553U /* "SNES" */
#define AUX_SNES_MAX_PAIRS    384         /* 384 stereo frames = 768 samples (3x default 128-pair slice) */
#define AUX_SNES_MAX_BLOCKS   256         /* 256 * 12B = 3072B = 4096 BRR samples/slice */

/* Physical/AUX addresses for the 3 shared zero-wait-state SRAM regions */
#define AUX_SNES_SLOT0_ADDR   0x132B0000U /* 16 KB TCSM0 */
#define AUX_SNES_SLOT1_ADDR   0xF4005000U /* Upper 12 KB of 32 KB TCSM1 (AUX VA) */
#define AUX_SNES_SLOT1_OFFSET 0x5000U     /* Offset inside main CPU's TCSM1 mmap */
#define AUX_SNES_SRAM_ADDR    0x132D0000U /* 12 KB contiguous SRAM */

/* Slot flag bits */
#define AUX_SNES_FLAG_STEREO  (1U << 0)
#define AUX_SNES_FLAG_INTERP  (1U << 1)   /* Authentic 4-pt Sony S-DSP Gaussian interp */
#define AUX_SNES_FLAG_ECHO    (1U << 2)   /* Echo buffer active */
#define AUX_SNES_FLAG_FIR     (1U << 3)   /* 8-tap Echo FIR filter active */
#define AUX_SNES_FLAG_SYNC_ECHO (1U << 4) /* Reload Z & Loop[16] from SRAM before FIR */

/* Voice flag bits */
#define AUX_SNES_CH_NOISE        (1U << 0)
#define AUX_SNES_CH_ECHO         (1U << 1)
#define AUX_SNES_CH_NEEDS_DECODE (1U << 2)
#define AUX_SNES_CH_LAST_BLOCK   (1U << 3)
#define AUX_SNES_CH_LOOP         (1U << 4)
#define AUX_SNES_CH_RESET_HIST   (1U << 5) /* Reset BRR previous[] & Gaussian hist[] */
#define AUX_SNES_CH_SYNC_HOST    (1U << 6) /* Load decoded[]/previous[]/sample from SRAM */

struct aux_snes_ch {
	uint32_t freq0;           /* ch->frequency * 985 / 1000 */
	uint32_t count;           /* 16.16 fractional phase */
	uint32_t sample_pointer;  /* 0..15 or LAST_SAMPLE (0xffffff) */
	uint32_t env_error;       /* 16.16 envelope phase */
	uint32_t erate;           /* current envelope rate */
	uint32_t erate_decay;     /* precomputed S9xSetEnvRate for DECAY */
	uint32_t erate_sustain;   /* precomputed S9xSetEnvRate for SUSTAIN */
	int32_t  envxx;           /* envx << 24 */
	int32_t  envx;            /* 0..127 */
	int32_t  envx_target;
	int32_t  sustain_level;   /* 0..8 */
	int16_t  volume_left;
	int16_t  volume_right;
	int16_t  left_vol_level;
	int16_t  right_vol_level;
	int16_t  sample;
	int16_t  next_sample;
	uint16_t blk_off;         /* starting index in slot->brr_blocks[] */
	uint16_t blk_cnt;         /* number of 9-byte BRR blocks packed for this voice */
	uint16_t play_pairs;      /* max stereo/mono output samples to synthesize */
	uint8_t  state;           /* SOUND_ATTACK .. SOUND_DECREASE_EXPONENTIAL */
	uint8_t  flags;           /* AUX_SNES_CH_* */
};

struct aux_snes_slot {
	/* 64-byte header */
	uint32_t n_pairs;         /* number of stereo pairs (or mono samples) <= AUX_SNES_MAX_PAIRS */
	uint32_t flags;           /* AUX_SNES_FLAG_* */
	uint32_t ch_active_mask;  /* bitmask of voices 0..7 active in this slice */
	int32_t  echo_fb;
	int32_t  mvol0;
	int32_t  mvol1;
	int32_t  evol0;
	int32_t  evol1;
	int32_t  filter_taps[8];  /* FilterTaps[0..7] */

	/* 8 channel descriptors (8 * 68 = 544 bytes) */
	struct aux_snes_ch ch[8];

	/* Packed 9-byte BRR blocks (padded to 12 bytes for aligned copies: 4608 bytes) */
	uint8_t  brr_blocks[AUX_SNES_MAX_BLOCKS][12];

	/* In-place Echo delay line slice (host writes input, AUX writes updated output: 4352 bytes) */
	int32_t  echo_io[AUX_SNES_MAX_PAIRS * 2];

	/* Final saturated 16-bit PCM output (2176 bytes) */
	int16_t  out_pcm[AUX_SNES_MAX_PAIRS * 2];
};

/* Persistent per-voice decode + 4-point Gaussian history in SRAM */
struct aux_snes_ch_persist {
	int16_t  decoded[16];     /* 32 bytes */
	int32_t  previous[2];     /* 8 bytes (BRR IIR prev0, prev1) */
	int16_t  gauss_hist[4];   /* 8 bytes (4-point Sony Gaussian ring: g0, g1, g2, g3) */
	int16_t  sample;          /* last output sample */
	int16_t  next_sample;     /* next decoded sample */
	uint32_t pad;             /* 56 bytes total */
};

struct aux_snes_sram {
	/* 64-byte control header */
	volatile uint32_t magic;
	volatile uint32_t submit_seq;
	volatile uint32_t done_seq;
	volatile uint32_t jobs_done;
	volatile int32_t  noise_gen;
	volatile uint32_t echo_z;
	volatile uint32_t pad[10];

	/* Persistent 8-tap Echo FIR history (64 bytes) */
	int32_t  echo_loop[16];

	/* Persistent per-voice BRR + Gaussian state (448 bytes) */
	struct aux_snes_ch_persist ch_state[8];
};

#endif /* _SNES_DSP_PROTO_H_ */
