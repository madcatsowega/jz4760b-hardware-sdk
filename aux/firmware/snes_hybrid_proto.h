#ifndef _SNES_HYBRID_PROTO_H_
#define _SNES_HYBRID_PROTO_H_

#include <stdint.h>

/* Unified JZ4760B 330 MHz AUX Hybrid Firmware (Phase 2: Async Pipelined Full-Frame S-PPU + S-DSP):
 *   - S-DSP Audio: 2 x 5632 B ping-pong slots in 16 KB TCSM0 (+ 4.6 KB persistent TileCache HI/Tags!)
 *   - S-PPU Async Full-Frame Multi-Band Rasterizer: upper 11.25 KB TCSM1 DMAGP1 + VPUTLB Arena
 *     with persistent 128-slot (8 KB) zero-wait decoded tile cache across TCSM1 + TCSM0 and
 *     selective 1 KB VRAM dirty-bitmask invalidation
 *   - Shared control, persistent S-DSP state/scratch, active band CGRAM/Clip/OAM & 2.9 KB stack in 12 KB SRAM
 */
#define AUX_SNES_HYB_MAGIC      0x534E4533U /* "SNE3" (Phase 2 Async Full-Frame) */

#define AUX_SNES_CMD_NONE       0U
#define AUX_SNES_CMD_DSP0       1U
#define AUX_SNES_CMD_DSP1       2U
#define AUX_SNES_CMD_PPU        3U

/* S-DSP constants (2 x 5632 B = 11264 B in TCSM0, leaving 5120 B for persistent TileCache HI + Tags!) */
#define AUX_SNES_MAX_PAIRS      256         /* 256 stereo pairs = 512 samples (2x 128-pair slice) */
#define AUX_SNES_MAX_BLOCKS     160         /* 160 * 12 B = 1920 B = 2560 BRR samples/slice */

/* Multi-band async frame limits (fits inside 64 KB DDR2 meta per double-buffered frame slot) */
#define AUX_SNES_MAX_BANDS      64
#define AUX_SNES_MAX_PALS       32
#define AUX_SNES_MAX_CLIPS      8
#define AUX_SNES_MAX_OBJS       4

/* Physical/AUX addresses for the 3 verified JZ4760B zero-wait SRAM regions */
#define AUX_SNES_TCSM0_ADDR     0x132B0000U /* 16 KB TCSM0: 2 x 5632B S-DSP + 128 tags/blank + 64 tiles */
#define AUX_SNES_ARENA_VA       0xF4005300U /* Upper 11.25 KB of 32 KB TCSM1 (AUX VA) */
#define AUX_SNES_ARENA_PA       0x132C5300U /* Upper 11.25 KB of 32 KB TCSM1 (DMAGP1 PA) */
#define AUX_SNES_SRAM_ADDR      0x132D0000U /* 12 KB contiguous SRAM */

/* S-DSP slot flag bits */
#define AUX_SNES_FLAG_STEREO    (1U << 0)
#define AUX_SNES_FLAG_INTERP    (1U << 1)   /* Authentic 4-pt Sony S-DSP Gaussian interp */
#define AUX_SNES_FLAG_ECHO      (1U << 2)   /* Echo buffer active */
#define AUX_SNES_FLAG_FIR       (1U << 3)   /* 8-tap Echo FIR filter active */
#define AUX_SNES_FLAG_SYNC_ECHO (1U << 4)

/* S-DSP voice flag bits */
#define AUX_SNES_CH_NOISE        (1U << 0)
#define AUX_SNES_CH_ECHO         (1U << 1)
#define AUX_SNES_CH_NEEDS_DECODE (1U << 2)
#define AUX_SNES_CH_LAST_BLOCK   (1U << 3)
#define AUX_SNES_CH_LOOP         (1U << 4)
#define AUX_SNES_CH_RESET_HIST   (1U << 5)
#define AUX_SNES_CH_SYNC_HOST    (1U << 6)

/* S-PPU band flag bits */
#define AUX_PPU_FLAG_TRANSP      (1U << 0)  /* Transparency / SubScreen color math active */
#define AUX_PPU_FLAG_PSEUDO      (1U << 1)  /* GFX.Pseudo active */
#define AUX_PPU_FLAG_BLANK       (1U << 2)  /* PPU.ForcedBlanking active */
#define AUX_PPU_FLAG_M7_HFLIP    (1U << 3)  /* PPU.Mode7HFlip */
#define AUX_PPU_FLAG_M7_VFLIP    (1U << 4)  /* PPU.Mode7VFlip */
#define AUX_PPU_FLAG_M7_EXTBG    (1U << 5)  /* (FillRAM[0x2133] & 0x40) Mode 7 EXTBG */
#define AUX_PPU_FLAG_M7_REP_SH   6U         /* Bits 7..6: PPU.Mode7Repeat (0..3) */
#define AUX_PPU_FLAG_DIRECT_COL  (1U << 8)  /* DirectColourMaps[] valid in DDR2 meta */

/* S-PPU frame-level flag bits */
#define AUX_FRAME_FLAG_FLUSH_TC  (1U << 0)  /* Force full 128-slot tile cache invalidation */

/* ============================================================================
 * S-DSP Structures + Persistent TileCache Upper Half in 16 KB TCSM0
 * ============================================================================ */

struct aux_snes_ch {
	uint32_t freq0;
	uint32_t count;
	uint32_t sample_pointer;
	uint32_t env_error;
	uint32_t erate;
	uint32_t erate_decay;
	uint32_t erate_sustain;
	int32_t  envxx;
	int32_t  envx;
	int32_t  envx_target;
	int32_t  sustain_level;
	int16_t  volume_left;
	int16_t  volume_right;
	int16_t  left_vol_level;
	int16_t  right_vol_level;
	int16_t  sample;
	int16_t  next_sample;
	uint16_t blk_off;
	uint16_t blk_cnt;
	uint16_t play_pairs;
	uint8_t  state;
	uint8_t  flags;
};

struct aux_snes_dsp_slot {
	/* 64-byte header */
	uint32_t n_pairs;
	uint32_t flags;
	uint32_t ch_active_mask;
	int32_t  echo_fb;
	int32_t  mvol0;
	int32_t  mvol1;
	int32_t  evol0;
	int32_t  evol1;
	int32_t  filter_taps[8];

	/* 8 channel descriptors (544 bytes) */
	struct aux_snes_ch ch[8];

	/* Packed 9-byte BRR blocks padded to 12 bytes (1920 bytes) */
	uint8_t  brr_blocks[AUX_SNES_MAX_BLOCKS][12];

	/* In-place Echo delay line slice (2048 bytes) */
	int32_t  echo_io[AUX_SNES_MAX_PAIRS * 2];

	/* Final saturated 16-bit PCM output (1024 bytes) */
	int16_t  out_pcm[AUX_SNES_MAX_PAIRS * 2];
};

struct aux_snes_dsp_slot_aligned {
	struct aux_snes_dsp_slot s;
	uint8_t pad[5632 - sizeof(struct aux_snes_dsp_slot)];
};

/* Exact 16,384-byte TCSM0 layout (0x132B0000):
 *   +0x0000 (11264 B): 2 x 5632 B S-DSP ping-pong slots
 *   +0x2C00 (  512 B): persistent 128-slot tile / Mode 7 tags
 *   +0x2E00 (  128 B): persistent 128-slot blank flags
 *   +0x2E80 (  384 B): spare
 *   +0x3000 ( 4096 B): upper 64 decoded tiles (slots 64..127; lower 64 live in TCSM1 Arena!)
 */
struct aux_snes_tcsm0 {
	struct aux_snes_dsp_slot_aligned dsp[2]; /* 11,264 B */
	uint32_t tcache_tags[128];               /*    512 B */
	uint8_t  tcache_blank[128];              /*    128 B */
	uint8_t  spare[384];                     /*    384 B */
	uint8_t  tcache_hi[64][64];              /*  4,096 B */
};

struct aux_snes_ch_persist {
	int16_t  decoded[16];
	int32_t  previous[2];
	int16_t  gauss_hist[4];
	int16_t  sample;
	int16_t  next_sample;
	uint32_t pad;
};

/* ============================================================================
 * S-PPU Structures (Double-Buffered DDR2 Frame Meta + Zero-Wait SRAM Workspace)
 * ============================================================================ */

struct aux_snes_bg_cfg {
	uint16_t sc_base;        /* PPU.BG[i].SCBase (in bytes = sc_base << 1) */
	uint16_t name_base;      /* PPU.BG[i].NameBase (in bytes = name_base << 1) */
	uint8_t  sc_size;        /* PPU.BG[i].SCSize (0..3) */
	uint8_t  bg_size;        /* PPU.BG[i].BGSize (0=8x8, 1=16x16) */
	uint8_t  pad[2];
};

struct aux_snes_clip {
	uint16_t count[6];
	uint16_t left[6][6];
	uint16_t right[6][6];
};

struct aux_snes_clip_pair {
	struct aux_snes_clip c[2]; /* 312 B */
	uint32_t pad[2];           /*   8 B -> 320 B aligned */
};

struct aux_snes_obj_info {
	int16_t  hpos;           /* PPU.OBJ[S].HPos (already normalized: -256 -> 256) */
	uint16_t name;           /* PPU.OBJ[S].Name */
	uint8_t  palette;        /* PPU.OBJ[S].Palette (0..7) */
	uint8_t  priority;       /* PPU.OBJ[S].Priority (0..3) */
	uint8_t  width_hflip;    /* bits 6..0 = GFX.OBJWidths[S], bit 7 = PPU.OBJ[S].HFlip */
	uint8_t  visible_tiles;  /* GFX.OBJVisibleTiles[S] */
};

/* Per-scanline scroll & Mode 7 matrix & OBJ lines (stored in contiguous DDR2 meta buf) */
struct aux_snes_line_data {
	struct {
		uint16_t voffset;
		uint16_t hoffset;
	} bg[4];
};

struct aux_snes_line_matrix {
	int16_t matrix_a;
	int16_t matrix_b;
	int16_t matrix_c;
	int16_t matrix_d;
	int16_t centre_x;
	int16_t centre_y;
};

struct aux_snes_obj_line {
	int16_t tiles;
	uint8_t rto_flags;
	uint8_t pad;
	struct {
		int8_t  sprite;
		uint8_t line;
	} obj[32];
};

/* 64-byte HDMA band descriptor (stored in DDR2 meta.bands[0..n_bands-1]) */
struct aux_snes_ppu_band {
	uint16_t start_y;         /* Inclusive start scanline */
	uint16_t end_y;           /* Inclusive end scanline */
	uint16_t fixed_colour;    /* GFX.FixedColour (RGB565) */
	uint16_t back_colour;     /* IPPU.ScreenColors[0] (RGB565) */
	uint16_t obj_name_base;   /* PPU.OBJNameBase */
	uint16_t obj_name_select; /* PPU.OBJNameSelect */
	uint16_t flags;           /* AUX_PPU_FLAG_* */
	uint8_t  bg_mode;         /* PPU.BGMode (0, 1, 3, 7) */
	uint8_t  bg3_priority;    /* PPU.BG3Priority */
	uint8_t  r212c;           /* GFX.r212c */
	uint8_t  r212d;           /* GFX.r212d */
	uint8_t  r2130;           /* GFX.r2130 */
	uint8_t  r2131;           /* GFX.r2131 */
	uint8_t  bg_forced;       /* PPU.BG_Forced */
	uint8_t  pal_idx;         /* Index into meta.pal_pool[0..31] */
	uint8_t  clip_idx;        /* Index into meta.clip_pool[0..7] */
	uint8_t  obj_idx;         /* Index into meta.obj_pool[0..3] (0xFF = none) */
	struct aux_snes_bg_cfg bg[4]; /* 32 bytes */
	uint32_t pad[2];          /* 8 bytes -> exact 64 bytes */
};

/* Layout of DDR2 per-frame PPU meta region (at slot_base + 0x30000, size = 54,272 B < 64 KB!) */
struct aux_snes_ppu_meta {
	struct aux_snes_line_data   line_data[240];               /* +0x0000:  3,840 B */
	struct aux_snes_line_matrix line_matrix[240];             /* +0x0F00:  2,880 B */
	struct aux_snes_obj_line    obj_lines[240];               /* +0x1A40: 16,320 B */
	uint16_t                    direct_color_maps[8][256];    /* +0x5A00:  4,096 B */
	struct aux_snes_ppu_band    bands[AUX_SNES_MAX_BANDS];    /* +0x6A00:  4,096 B */
	uint16_t                    pal_pool[AUX_SNES_MAX_PALS][256]; /* +0x7A00: 16,384 B */
	struct aux_snes_clip_pair   clip_pool[AUX_SNES_MAX_CLIPS];    /* +0xBA00:  2,560 B */
	struct aux_snes_obj_info    obj_pool[AUX_SNES_MAX_OBJS][128]; /* +0xC400:  4,096 B */
};                                                                /* Total:   54,272 B */

/* 64-byte Async Full-Frame PPU job descriptor in 12 KB SRAM (tiny, 16-word write by Core 0!) */
struct aux_snes_ppu_job {
	uint32_t vram_phys;       /* DDR2 phys base of 64 KB VRAM snapshot */
	uint32_t screen_phys;     /* DDR2 phys base of 256x240x2 RGB565 AuxScreen */
	uint32_t meta_phys;       /* DDR2 phys base of struct aux_snes_ppu_meta */
	uint32_t vram_dirty_lo;   /* Bitmask of dirty 1 KB VRAM blocks 0..31 since last AUX frame */
	uint32_t vram_dirty_hi;   /* Bitmask of dirty 1 KB VRAM blocks 32..63 since last AUX frame */
	uint16_t n_bands;         /* Number of HDMA bands in meta.bands[0..n_bands-1] */
	uint16_t flags;           /* AUX_FRAME_FLAG_* */
	uint8_t  y_step;          /* 1 = full 224p, 2 = halfRes */
	uint8_t  y_parity;        /* GFX.HalfResParity (0 or 1) */
	uint8_t  pad0[2];

	/* Telemetry written by AUX (20 bytes) */
	uint32_t aux_strips_done;
	uint32_t aux_tiles_drawn;
	uint32_t aux_tile_miss;
	uint32_t aux_m7_miss;
	uint32_t aux_bands_done;

	uint32_t pad1[4];         /* pad to 64 bytes */
};

/* Lives in 12 KB zero-wait SRAM (0x132D0000): total ~9.2 KB (< 12,288 B, >= 2.9 KB stack!) */
struct aux_snes_hybrid_sram {
	/* 64-byte control header */
	volatile uint32_t magic;
	volatile uint32_t submit_seq;       /* S-DSP FIFO submit seq (high priority) */
	volatile uint32_t done_seq;         /* S-DSP FIFO done seq */
	volatile uint32_t jobs_done;        /* Total jobs (DSP + PPU) */
	volatile uint32_t dsp_jobs;
	volatile uint32_t ppu_jobs;
	volatile uint32_t slot_cmd[4];      /* S-DSP 4-entry FIFO commands */
	volatile int32_t  noise_gen;
	volatile uint32_t echo_z;
	volatile uint32_t ppu_submit_seq;   /* Independent S-PPU async frame submit seq */
	volatile uint32_t ppu_done_seq;     /* Independent S-PPU async frame done seq */
	volatile uint32_t pad[2];

	/* Persistent S-DSP 8-tap Echo FIR history (64 bytes) */
	int32_t  echo_loop[16];

	/* Persistent S-DSP per-voice BRR + Gaussian state (448 bytes) */
	struct aux_snes_ch_persist ch_state[8];

	/* S-PPU async frame job descriptor (64 bytes) */
	struct aux_snes_ppu_job ppu_job;

	/* Active band workspace in zero-wait SRAM (pulled by AUX via DMAGP1 on demand!) */
	struct aux_snes_ppu_band active_band;      /*    64 B */
	struct aux_snes_clip     clip[2];          /*   312 B */
	uint32_t                 clip_pad[2];      /*     8 B */
	uint16_t                 screen_colors[256]; /* 512 B */
	struct aux_snes_obj_info obj_info[128];    /* 1,024 B */

	/* S-DSP zero-wait scratch buffers (4672 bytes) */
	int32_t  MixBuffer[AUX_SNES_MAX_PAIRS * 2];
	int32_t  EchoBuffer[AUX_SNES_MAX_PAIRS * 2];
	int32_t  FirWin[16 + 128];

	/* Sony 11-bit 4-tap Gaussian table (2048 bytes, initialized once by host) */
	int16_t  gauss[1024];
};

#endif /* _SNES_HYBRID_PROTO_H_ */
