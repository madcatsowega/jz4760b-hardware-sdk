#ifndef _PCSX_HYBRID_PROTO_H_
#define _PCSX_HYBRID_PROTO_H_

#include <stdint.h>

#define AUX_HYBRID_MAGIC     0x50535833U /* "PSX3" (SPU + MDEC + DMAGP1 Half-Screen GPU) */

#define AUX_CMD_NONE         0U
#define AUX_CMD_SPU          1U
#define AUX_CMD_SPU0         1U
#define AUX_CMD_MDEC         2U
#define AUX_CMD_GPU          3U
#define AUX_CMD_SPU1         4U

/* SPU constants: 2 x 8 KB ping-pong slots inside 16 KB TCSM0 (7936 B each <= 8192 B!) */
#define AUX_SPU_MAX_NS       192
#define AUX_SPU_MAX_BLOCKS   240         /* 240 * 16 = 3840 bytes */
#define AUX_SPU_SB_SIZE      36          /* matches spu_pcsxrearmed SB_SIZE */

/* MDEC constants (fits cleanly inside 16 KB slot: 64 + 4096 + 11520 = 15680 B) */
#define AUX_MDEC_MAX_RL      2048        /* 2048 u16 halfwords = 4096 bytes */
#define AUX_MDEC_MAX_OUT     11520       /* 15 * 768 B (RGB24) or 22 * 512 B (RGB15) */
#define AUX_MDEC_FLAG_RGB15  (1U << 0)   /* 1 = 15-bit RGB555, 0 = 24-bit RGB888 */
#define AUX_MDEC_FLAG_BW     (1U << 1)   /* 1 = grayscale (Config.Mdec) */
#define AUX_MDEC_FLAG_STP    (1U << 2)   /* 1 = set bit 15 STP on RGB15 */

/* GPU display-list primitive flags (packed in hdr0 bits 15..8) */
#define AUX_GPU_PF_LIGHT     (1U << 0)   /* Lighting enabled for this prim */
#define AUX_GPU_PF_BLEND     (1U << 1)   /* Semi-transparency enabled */
#define AUX_GPU_PF_QUAD      (1U << 2)   /* 4-vertex polygon */
#define AUX_GPU_PF_BLITMASK  (1U << 3)   /* Apply blit_mask horizontal pixel skip */
#define AUX_GPU_PF_BMODE_SH  4U          /* Bits 5..4: PS1 blend mode 0..3 */
#define AUX_GPU_PF_MASKING   (1U << 6)   /* Check destination bit 15 before write */
#define AUX_GPU_PF_PIXELMSB  (1U << 7)   /* Force bit 15 = 1 on written pixels */

/* Physical/AUX addresses for the 3 verified JZ4760B zero-wait SRAM regions */
#define AUX_HYB_SLOT0_ADDR   0x132B0000U /* 16 KB TCSM0 */
#define AUX_HYB_SLOT1_ADDR   0xF4004000U /* Upper 16 KB of 32 KB TCSM1 (AUX VA) */
#define AUX_HYB_SLOT1_PADDR  0x132C4000U /* Upper 16 KB of 32 KB TCSM1 (DMAGP1 PA) */
#define AUX_HYB_SLOT1_OFFSET 0x4000U     /* Offset inside main CPU's TCSM1 mmap */
#define AUX_HYB_SRAM_ADDR    0x132D0000U /* 12 KB contiguous SRAM Bank 0 */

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

struct aux_mdec_slot {
	/* 64-byte header */
	uint32_t n_blocks;       /* macroblocks requested (1..15 for RGB24, 1..22 for RGB15) */
	uint32_t flags;          /* AUX_MDEC_FLAG_* */
	uint32_t rl_max_words;   /* valid u16 words in rl_in[] (<= AUX_MDEC_MAX_RL) */
	uint32_t rl_consumed;    /* written by AUX: exact u16 words consumed */
	uint32_t blocks_done;    /* written by AUX: macroblocks decoded */
	uint32_t pad[11];

	/* Compressed RLE halfwords (4096 bytes) */
	uint16_t rl_in[AUX_MDEC_MAX_RL];

	/* Decoded pixel output (11520 bytes) */
	uint8_t  out_px[AUX_MDEC_MAX_OUT];
};

/* 8192-byte aligned SPU half-slot so spu[0] & spu[1] ping-pong cleanly in 16 KB TCSM0 */
struct aux_spu_slot_aligned {
	struct aux_spu_slot s;
	uint8_t pad[8192 - sizeof(struct aux_spu_slot)];
};

union aux_hybrid_slot {
	struct aux_spu_slot_aligned spu[2];
	struct aux_mdec_slot mdec;
};

/* 64-byte GPU job descriptor (passed via SRAM; GPU uses upper 16 KB TCSM1 for DMAGP1 arena) */
struct aux_gpu_job {
	uint32_t vram_phys;      /* DDR2 physical base of 1 MB PS1 VRAM */
	uint32_t dl_phys;        /* DDR2 physical base of display list */
	uint32_t dl_words;       /* Number of u32 words in display list */
	uint16_t strip_x0;       /* Even-aligned X start of VRAM band */
	uint16_t strip_x1;       /* Even-aligned X end of VRAM band (<= strip_x0 + 640) */
	uint16_t band_y0;        /* Start Y of AUX half-screen region (y_split) */
	uint16_t band_y1;        /* End Y of AUX half-screen region (DrawingArea[3]) */
	uint32_t init_gp1;       /* Initial GPU_GP1 (texpage/blend/tmode) */
	uint32_t init_texwin;    /* Initial GP0(0xE2) TextureWindowCur */
	int16_t  init_off_x;     /* Initial DrawingOffset[0] */
	int16_t  init_off_y;     /* Initial DrawingOffset[1] */
	uint16_t init_draw_x0;   /* Initial DrawingArea[0] */
	uint16_t init_draw_x1;   /* Initial DrawingArea[2] */
	uint16_t init_draw_y0;   /* Initial DrawingArea[1] */
	uint16_t init_draw_y1;   /* Initial DrawingArea[3] */
	uint8_t  blit_mask;      /* gpu_unai.blit_mask (0, 0xA4, 0xAA) */
	uint8_t  ilace_mask;     /* gpu_unai.ilace_mask */
	uint8_t  init_masking;   /* gpu_unai.Masking != 0 */
	uint8_t  init_msb;       /* gpu_unai.PixelMSB != 0 */
	uint32_t aux_bands_done; /* Telemetry written by AUX */
	uint32_t aux_prims_done; /* Telemetry written by AUX */
	uint32_t aux_tile_miss;  /* Telemetry written by AUX */
	uint32_t pad0;
};

/* Lives in 12 KB zero-wait SRAM (0x132D0000): total = 12,284 B (<= 12,288 B!) */
struct aux_hybrid_sram {
	/* 64-byte control header (total_submit/total_done at +0x04/+0x08 for /proc/jz_aux_stat!) */
	volatile uint32_t magic;        /* +0x00 */
	volatile uint32_t total_submit; /* +0x04: spu_submit + gpu_submit (written by Main CPU) */
	volatile uint32_t total_done;   /* +0x08: spu_done + gpu_done (written by AUX) */
	volatile uint32_t jobs_done;    /* +0x0C: mirrors total_done */
	volatile uint32_t spu_jobs;     /* +0x10 */
	volatile uint32_t mdec_jobs;    /* +0x14 */
	volatile uint32_t spu_cmd[2];   /* +0x18..+0x1C */
	volatile uint32_t noise_count;  /* +0x20 */
	volatile uint32_t noise_val;    /* +0x24 */
	volatile uint32_t gpu_jobs;     /* +0x28 */
	volatile uint32_t gpu_submit;   /* +0x2C: independent GPU doorbell (Main CPU) */
	volatile uint32_t gpu_done;     /* +0x30: independent GPU done (AUX) */
	volatile uint32_t spu_submit;   /* +0x34: independent SPU/MDEC ring (Main CPU) */
	volatile uint32_t spu_done;     /* +0x38: independent SPU/MDEC done (AUX) */
	volatile uint32_t pad0;         /* +0x3C */

	/* 64-byte GPU job descriptor */
	struct aux_gpu_job gpu_job;

	/* Persistent SPU per-channel ADPCM & interpolation history (3456 bytes) */
	int32_t SB[24 * AUX_SPU_SB_SIZE];

	/* Double-buffered Voice 1 and Voice 3 decode outputs (768 + 768 = 1536 bytes) */
	int16_t decode_v1[2][AUX_SPU_MAX_NS];
	int16_t decode_v3[2][AUX_SPU_MAX_NS];

	/* Persistent MDEC scaled quantization tables (256 + 256 = 512 bytes) */
	int32_t iq_y[64];
	int32_t iq_uv[64];

	/* Moved from low TCSM1 .bss to free 2.5 KB of TCSM1 code space! */
	int32_t RateTableAdd[128];   /* 512 B */
	int32_t RateTableSub[128];   /* 512 B */
	union {
		int32_t ChanBuf[AUX_SPU_MAX_NS];
		int32_t MdecBlk[6 * 64];
	} scratch;                   /* 1536 B */

	/* 5-bit texture lighting LUT (identical to gpu_unai.LightLUT, 1024 B) */
	uint8_t LightLUT[32 * 32];   /* 1024 B */

	/* Fast 256-entry reciprocal table (1<<30)/d for 4-cycle edge slopes (1024 B) */
	uint32_t inv_tab[256];       /* 1024 B */

	/* PS1 SPU Gaussian table moved from TCSM1 .rodata -> SRAM (+2 KB stack headroom!) */
	int16_t gauss[1024];         /* 2048 B (populated once by pcsx_aux_init) */
};

#endif /* _PCSX_HYBRID_PROTO_H_ */
