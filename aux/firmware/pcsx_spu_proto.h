#ifndef _PCSX_SPU_PROTO_H_
#define _PCSX_SPU_PROTO_H_

#include <stdint.h>

#define AUX_SPU_MAGIC        0x53505531U /* "SPU1" */
#define AUX_SPU_MAX_NS       384
#define AUX_SPU_MAX_BLOCKS   544         /* 544 * 16 = 8704 bytes = 15,232 samples/slice */
#define AUX_SPU_SB_SIZE      36          /* matches spu_pcsxrearmed SB_SIZE = 32 + 4 */

/* Physical/AUX addresses for the 3 shared regions */
#define AUX_SPU_SLOT0_ADDR   0x132B0000U /* 16 KB TCSM0 */
#define AUX_SPU_SLOT1_ADDR   0xF4004000U /* Upper 16 KB of 32 KB TCSM1 (AUX VA) */
#define AUX_SPU_SLOT1_OFFSET 0x4000U     /* Offset inside main CPU's TCSM1 mmap */
#define AUX_SPU_SRAM_ADDR    0x132D0000U /* 12 KB contiguous SRAM */

struct aux_spu_ch {
	int32_t  spos;
	int32_t  sbpos;
	int32_t  sinc;
	int32_t  ns_to;
	int16_t  vol_l;
	int16_t  vol_r;
	uint16_t blk_off;
	uint16_t blk_cnt;
	uint8_t  adsr_state;
	uint8_t  adsr_attack_exp;
	uint8_t  adsr_attack_rate;
	uint8_t  adsr_decay_rate;
	uint8_t  adsr_sustain_lvl;
	uint8_t  adsr_sustain_exp;
	uint8_t  adsr_sustain_inc;
	uint8_t  adsr_sustain_rate;
	uint8_t  adsr_release_exp;
	uint8_t  adsr_release_rate;
	uint8_t  flags; /* bit 0: noise, bit 1: rvb_active */
	uint8_t  pad0;
	int32_t  adsr_env_vol;
};

struct aux_spu_slot {
	/* 64-byte header */
	uint32_t ns_to;
	uint32_t interp_mode;
	uint32_t do_rvb;
	uint32_t spu_ctrl;
	uint32_t channels_new;
	uint32_t channels_on;
	uint32_t channels_silent;
	uint32_t decode_pos;
	uint32_t rvb_addr;
	uint32_t total_blocks;
	uint32_t decode_dirty_ch; /* written by AUX */
	uint32_t pad[5];

	/* 24 channel descriptors (960 bytes) */
	struct aux_spu_ch ch[24];

	/* Packed 16-byte ADPCM blocks in decode order (8704 bytes) */
	uint8_t adpcm_blocks[AUX_SPU_MAX_BLOCKS][16];

	/* Mixed stereo 32-bit output (3072 + 3072 = 6144 bytes) */
	int32_t SSumLR[AUX_SPU_MAX_NS * 2];
	int32_t RVB[AUX_SPU_MAX_NS * 2];
};

struct aux_spu_sram {
	/* 64-byte control header */
	volatile uint32_t magic;
	volatile uint32_t submit_seq;
	volatile uint32_t done_seq;
	volatile uint32_t jobs_done;
	volatile uint32_t noise_count;
	volatile uint32_t noise_val;
	volatile uint32_t pad[10];

	/* Shared per-channel ADPCM & interpolation history (3456 bytes) */
	int32_t SB[24 * AUX_SPU_SB_SIZE];

	/* Double-buffered Voice 1 and Voice 3 decode outputs (1536 + 1536 bytes) */
	int16_t decode_v1[2][AUX_SPU_MAX_NS];
	int16_t decode_v3[2][AUX_SPU_MAX_NS];
};

#endif /* _PCSX_SPU_PROTO_H_ */
