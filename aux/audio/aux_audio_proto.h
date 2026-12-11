#ifndef _AUX_AUDIO_PROTO_H_
#define _AUX_AUDIO_PROTO_H_

#include <stdint.h>

#define AUX_AUD_MAGIC          0x41554431U /* "AUD1" */
#define AUX_AUD_MAX_FRAMES     1024        /* 1024 stereo frames = 23.2 ms @ 44.1 kHz */
#define AUX_FM_MAX_VOICES      40          /* 40 simultaneous 4-op FM voices (160 operators!) */

/* Physical/AUX addresses (exact JZ4760B 32KB TCSM1 + 16KB TCSM0 + 12KB SRAM Bank 0) */
#define AUX_AUD_BANK_ADDR      0x132B0000U /* 16 KB TCSM0: command header + 40 FM voices */
#define AUX_AUD_BUF_ADDR       0xF4004000U /* Upper 16 KB of 32 KB TCSM1 (AUX VA) */
#define AUX_AUD_BUF_OFFSET     0x4000U     /* Offset inside main CPU's TCSM1 mmap */
#define AUX_AUD_SRAM_ADDR      0x132D0000U /* 12 KB SRAM Bank 0: control + sine/log/vib tables */

/* Audio coprocessor operations */
#define AUX_AUD_OP_NOP         0U
#define AUX_AUD_OP_FMMIDI      1U          /* Render active FM voices into mix_lr + optional saturate */
#define AUX_AUD_OP_MIX_S16     2U          /* Mix in_pcm (stereo/mono) * gain into mix_lr + optional sat */
#define AUX_AUD_OP_SATURATE    3U          /* Saturate mix_lr -> out_pcm with MXU (optional soft-limit) */
#define AUX_AUD_OP_RESAMPLE    4U          /* Fixed-point linear resample in_pcm -> mix_lr */

/* Command flags */
#define AUX_AUD_FLAG_CLEAR_MIX (1U << 0)   /* Zero mix_lr before accumulating */
#define AUX_AUD_FLAG_SATURATE  (1U << 1)   /* Saturate mix_lr -> out_pcm after op */
#define AUX_AUD_FLAG_MONO_IN   (1U << 2)   /* Input in_pcm is mono (for MIX_S16 / RESAMPLE) */
#define AUX_AUD_FLAG_SOFT_LIM  (1U << 3)   /* Apply soft limiter on saturate */

/* Envelope states matching midisynth::envelope_generator */
enum {
	AUX_EG_ATTACK = 0,
	AUX_EG_ATTACK_RELEASE,
	AUX_EG_DECAY,
	AUX_EG_DECAY_RELEASE,
	AUX_EG_SUSTAIN,
	AUX_EG_RELEASE,
	AUX_EG_SOUNDOFF,
	AUX_EG_FINISHED
};

/* 68 bytes per FM operator */
struct aux_fm_op {
	uint32_t swg_pos;
	uint32_t swg_step;
	uint32_t eg_current;
	uint32_t fAR;
	uint32_t fDR;
	uint32_t fSR;
	uint32_t fRR;
	uint32_t fSL;
	uint32_t fTL;
	uint32_t fTL_log;      /* precomputed (uint32_t)(65536 * LOGTABLE_FACTOR * log10(fTL)) */
	uint32_t fOR;
	uint32_t fSS;
	uint32_t fDRR;
	uint32_t fDSS;
	int32_t  ams_factor;
	int32_t  ams_bias;
	uint32_t eg_state;     /* AUX_EG_* */
};

/* 320 bytes per 4-operator FM voice */
struct aux_fm_voice {
	struct aux_fm_op op[4];       /* 272 bytes */
	uint32_t ams_pos, ams_step;   /* 8 bytes */
	uint32_t vib_pos, vib_step;   /* 8 bytes */
	uint32_t trm_pos, trm_step;   /* 8 bytes */
	int32_t  feedback;            /* 4 bytes */
	int32_t  left;                /* 4 bytes (already includes velocity >> 7) */
	int32_t  right;               /* 4 bytes */
	int32_t  tremolo_depth;       /* 4 bytes */
	int32_t  vibrato_depth;       /* 4 bytes */
	uint8_t  alg;                 /* 0..7 */
	uint8_t  fb;                  /* shift count (31, 6, 5, 4, 3, 2, 1, 0) */
	uint8_t  ams_enable;          /* 0 or 1 */
	uint8_t  active;              /* 1 while playing, set to 0 by AUX when finished */
};

/* TCSM0 (16 KB @ 0x132B0000): 64B header + 40 * 320B = 12,864 bytes */
struct aux_audio_bank {
	uint32_t op;                  /* AUX_AUD_OP_* */
	uint32_t n_frames;            /* <= AUX_AUD_MAX_FRAMES (1024) */
	uint32_t flags;               /* AUX_AUD_FLAG_* */
	uint32_t voice_mask_lo;       /* active voices 0..31 */
	uint32_t voice_mask_hi;       /* active voices 32..39 */
	uint32_t finished_mask_lo;    /* written by AUX: voices that finished in this render */
	uint32_t finished_mask_hi;    /* written by AUX */
	int32_t  gain_l;              /* Q14 gain for MIX_S16 / RESAMPLE (16384 = 1.0) */
	int32_t  gain_r;              /* Q14 gain */
	uint32_t in_frames;           /* input frame count for MIX_S16 / RESAMPLE */
	uint32_t resamp_pos;          /* 16.16 phase for RESAMPLE (updated by AUX) */
	uint32_t resamp_step;         /* 16.16 step for RESAMPLE */
	int32_t  soft_lim_scale;      /* Q15 scale for soft limiter when total_vol > 1.0 */
	uint32_t pad[3];

	struct aux_fm_voice voices[AUX_FM_MAX_VOICES];
};

/* Upper 16 KB of 32 KB TCSM1 (@ 0xF4004000): exactly 16,384 bytes */
struct aux_audio_buf {
	int32_t mix_lr[AUX_AUD_MAX_FRAMES * 2];   /* 8,192 bytes */
	int16_t out_pcm[AUX_AUD_MAX_FRAMES * 2];  /* 4,096 bytes */
	int16_t in_pcm[AUX_AUD_MAX_FRAMES * 2];   /* 4,096 bytes */
};

/* SRAM Bank 0 (12 KB @ 0x132D0000): 64B header + exact FM lookup tables = 11,336 bytes */
struct aux_audio_sram {
	volatile uint32_t magic;
	volatile uint32_t submit_seq;
	volatile uint32_t done_seq;
	volatile uint32_t jobs_done;
	volatile uint32_t pad[12];

	/* Exact quarter-wave of 4096-entry sine table (1025 * 2 = 2050B, padded to 2052B) */
	int16_t  sine_q[1026];
	/* Exact 4096-entry log table (8192 bytes) */
	uint16_t log_tbl[4096];
	/* 257-entry vibrato table covering [-8192..+8192] in steps of 64 (1028 bytes) */
	int32_t  vib_tbl[257];
};

#endif /* _AUX_AUDIO_PROTO_H_ */
