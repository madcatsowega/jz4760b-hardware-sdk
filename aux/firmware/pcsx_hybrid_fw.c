#include <stdint.h>
#include "pcsx_hybrid_proto.h"

/* Verified MXU 1.0 SIMD mixing kernels running on the 330 MHz AUX core */
extern void mix_chan_mxu(int *SSumLR, const int *ChanBuf, int count, unsigned int lv_rv);
extern void mix_chan_rvb_mxu(int *SSumLR, const int *ChanBuf, int count, unsigned int lv_rv, int *rvb);

#define ADSR_ATTACK   0
#define ADSR_DECAY    1
#define ADSR_SUSTAIN  2
#define ADSR_RELEASE  3

/* RateTableAdd/Sub in 12 KB SRAM (read once/ch); ChanBuf & MdecBlk in 1-cycle TCSM1
 * (0xF4005000 = ARENA_STRIP_VA, 100% unused whenever aux_service_spu_mdec runs!);
 * 1 KB mirror-symmetric Gaussian LUT in 1-cycle TCSM1 .rodata (+1.6 KB stack headroom!). */
#define RateTableAdd (((struct aux_hybrid_sram *)AUX_HYB_SRAM_ADDR)->RateTableAdd)
#define RateTableSub (((struct aux_hybrid_sram *)AUX_HYB_SRAM_ADDR)->RateTableSub)
#define ChanBuf      ((int32_t *)0xF4005400U)
#define MdecBlk      ((int32_t *)0xF4005400U)
#include "pcsx_gauss_half.h"

extern void process_gpu_job(struct aux_hybrid_sram *sram);

static inline void zero_words(int32_t *dst, uint32_t count)
{
	while (count--)
		*dst++ = 0;
}

static inline int32_t sat16(int32_t v)
{
	if (v < -32768) return -32768;
	if (v > 32767) return 32767;
	return v;
}

/* ============================================================================
 * PART 1: PS1 SPU (24-ch ADPCM + Gaussian/Cubic/Simple/NoInt + ADSR + MXU Mix)
 * ============================================================================ */

static void init_adsr_tables(void)
{
	int lcv, denom;
	for (lcv = 0; lcv < 48; lcv++) {
		RateTableAdd[lcv] = (7 - (lcv & 3)) << (11 + 16 - (lcv >> 2));
		RateTableSub[lcv] = (-8 + (lcv & 3)) << (11 + 16 - (lcv >> 2));
	}
	for (; lcv < 128; lcv++) {
		denom = 1 << ((lcv >> 2) - 11);
		RateTableAdd[lcv] = ((7 - (lcv & 3)) << 16) / denom;
		RateTableSub[lcv] = ((-8 + (lcv & 3)) << 16) / denom;
		if (RateTableAdd[lcv] == 0)
			RateTableAdd[lcv] = 1;
	}
}

static void start_sound_sb(int32_t *SB)
{
	SB[26] = 0;
	SB[27] = 0;
	SB[28] = 0;
	SB[29] = 0;
	SB[30] = 0;
	SB[31] = 0;
}

static void decode_block_data(int32_t *dest, const uint8_t *src, int predict_nr, int shift_factor)
{
	static const int f[16][2] = {
		{   0,   0 },
		{  60,   0 },
		{ 115, -52 },
		{  98, -55 },
		{ 122, -60 }
	};
	int nSample;
	int fa, s_1, s_2, d, s;

	if (predict_nr > 4) predict_nr = 0;
	s_1 = dest[27];
	s_2 = dest[26];

	for (nSample = 0; nSample < 28; src++) {
		d = (int)*src;
		s = (int)(int16_t)((d & 0x0f) << 12);
		fa = s >> shift_factor;
		fa += ((s_1 * f[predict_nr][0]) >> 6) + ((s_2 * f[predict_nr][1]) >> 6);
		s_2 = s_1;
		s_1 = fa;
		dest[nSample++] = fa;

		s = (int)(int16_t)((d & 0xf0) << 8);
		fa = s >> shift_factor;
		fa += ((s_1 * f[predict_nr][0]) >> 6) + ((s_2 * f[predict_nr][1]) >> 6);
		s_2 = s_1;
		s_1 = fa;
		dest[nSample++] = fa;
	}
}

static inline void decode_next_packed(const uint8_t (*blocks)[16], uint32_t *cursor,
                                      uint32_t end, int32_t *SB)
{
	if (*cursor < end) {
		const uint8_t *blk = blocks[(*cursor)++];
		int predict_nr = blk[0];
		int shift_factor = predict_nr & 0xf;
		predict_nr >>= 4;
		decode_block_data(SB, blk + 2, predict_nr, shift_factor);
	}
}

static void interpolate_up(int32_t *SB, int32_t sinc)
{
	if (SB[32] == 1) {
		const int32_t id1 = SB[30] - SB[29];
		const int32_t id2 = SB[31] - SB[30];
		SB[32] = 0;
		if (id1 > 0) {
			if (id2 < id1) { SB[28] = id1; SB[32] = 2; }
			else if (id2 < (id1 << 1)) SB[28] = (id1 * sinc) >> 16;
			else SB[28] = (id1 * sinc) >> 17;
		} else {
			if (id2 > id1) { SB[28] = id1; SB[32] = 2; }
			else if (id2 > (id1 << 1)) SB[28] = (id1 * sinc) >> 16;
			else SB[28] = (id1 * sinc) >> 17;
		}
	} else if (SB[32] == 2) {
		SB[32] = 0;
		SB[28] = (SB[28] * sinc) >> 17;
		SB[29] += SB[28];
	} else {
		SB[29] += SB[28];
	}
}

static void interpolate_down(int32_t *SB, int32_t sinc)
{
	if (sinc >= 0x20000) {
		SB[29] += (SB[30] - SB[29]) / 2;
		if (sinc >= 0x30000)
			SB[29] += (SB[31] - SB[30]) / 2;
	}
}

#define gval0   (((int16_t *)(&SB[29]))[gpos & 3])
#define gval(x) ((int32_t)((int16_t *)(&SB[29]))[(gpos + (x)) & 3])

static void do_samples_noint(const uint8_t (*blocks)[16], uint32_t blk_start, uint32_t blk_end,
                             int ns_to, int32_t *SB, int32_t sinc, int32_t spos, int32_t sbpos)
{
	int ns;
	int32_t fa = SB[29];
	uint32_t cur = blk_start;

	for (ns = 0; ns < ns_to; ns++) {
		spos += sinc;
		while (spos >= 0x10000) {
			fa = SB[sbpos++];
			if (sbpos >= 28) {
				sbpos = 0;
				decode_next_packed(blocks, &cur, blk_end, SB);
			}
			spos -= 0x10000;
		}
		ChanBuf[ns] = fa;
	}
	SB[29] = fa;
}

static void do_samples_simple(const uint8_t (*blocks)[16], uint32_t blk_start, uint32_t blk_end,
                              int ns_to, int32_t *SB, int32_t sinc, int32_t spos, int32_t sbpos)
{
	int ns;
	uint32_t cur = blk_start;

	for (ns = 0; ns < ns_to; ns++) {
		spos += sinc;
		while (spos >= 0x10000) {
			int32_t fa = sat16(SB[sbpos++]);
			if (sbpos >= 28) {
				sbpos = 0;
				decode_next_packed(blocks, &cur, blk_end, SB);
			}
			SB[28] = 0;
			SB[29] = SB[30];
			SB[30] = SB[31];
			SB[31] = fa;
			SB[32] = 1;
			spos -= 0x10000;
		}
		if (sinc < 0x10000)
			interpolate_up(SB, sinc);
		else
			interpolate_down(SB, sinc);
		ChanBuf[ns] = SB[29];
	}
}

static void do_samples_gauss(const uint8_t (*blocks)[16], uint32_t blk_start, uint32_t blk_end,
                             int ns_to, int32_t *SB, int32_t sinc, int32_t spos, int32_t sbpos)
{
	int ns;
	uint32_t cur = blk_start;
	int gpos = SB[28] & 3;
	int16_t *garr = (int16_t *)(&SB[29]);
	int32_t gv0 = garr[gpos];
	int32_t gv1 = garr[(gpos + 1) & 3];
	int32_t gv2 = garr[(gpos + 2) & 3];
	int32_t gv3 = garr[(gpos + 3) & 3];

	for (ns = 0; ns < ns_to; ns++) {
		spos += sinc;
		while (spos >= 0x10000) {
			int32_t fa = sat16(SB[sbpos++]);
			if (sbpos >= 28) {
				sbpos = 0;
				decode_next_packed(blocks, &cur, blk_end, SB);
			}
			gv0 = gv1;
			gv1 = gv2;
			gv2 = gv3;
			gv3 = (int16_t)fa;
			gpos = (gpos + 1) & 3;
			spos -= 0x10000;
		}
		int idx = (spos >> 8) & 0xFF;
		int midx = 255 - idx;
		int32_t vr = (gauss_g0[idx] * gv0) & ~2047;
		vr += (gauss_g1[idx] * gv1) & ~2047;
		vr += (gauss_g1[midx] * gv2) & ~2047;
		vr += (gauss_g0[midx] * gv3) & ~2047;
		ChanBuf[ns] = vr >> 11;
	}
	SB[28] = gpos;
	garr[gpos] = (int16_t)gv0;
	garr[(gpos + 1) & 3] = (int16_t)gv1;
	garr[(gpos + 2) & 3] = (int16_t)gv2;
	garr[(gpos + 3) & 3] = (int16_t)gv3;
}

static void do_samples_cubic(const uint8_t (*blocks)[16], uint32_t blk_start, uint32_t blk_end,
                             int ns_to, int32_t *SB, int32_t sinc, int32_t spos, int32_t sbpos)
{
	int ns;
	uint32_t cur = blk_start;

	for (ns = 0; ns < ns_to; ns++) {
		spos += sinc;
		while (spos >= 0x10000) {
			int32_t fa = sat16(SB[sbpos++]);
			if (sbpos >= 28) {
				sbpos = 0;
				decode_next_packed(blocks, &cur, blk_end, SB);
			}
			int gpos = SB[28];
			gval0 = (int16_t)fa;
			SB[28] = (gpos + 1) & 3;
			spos -= 0x10000;
		}
		int32_t xd = (spos >> 1) + 1;
		int gpos = SB[28];
		int32_t fa = gval(3) - 3 * gval(2) + 3 * gval(1) - gval0;
		fa *= (xd - (2 << 15)) / 6;
		fa >>= 15;
		fa += gval(2) - gval(1) - gval(1) + gval0;
		fa *= (xd - (1 << 15)) >> 1;
		fa >>= 15;
		fa += gval(1) - gval0;
		fa *= xd;
		fa >>= 15;
		ChanBuf[ns] = fa + gval0;
	}
}

static void do_lsfr_samples(int ns_to, uint32_t ctrl, volatile uint32_t *pNoiseCount, volatile uint32_t *pNoiseVal)
{
	uint32_t counter = *pNoiseCount;
	uint32_t val = *pNoiseVal;
	uint32_t level = 0x8000U >> ((ctrl >> 10) & 0x0fU);
	int ns;

	for (ns = 0; ns < ns_to; ns++) {
		counter += 2;
		if (counter >= level) {
			uint32_t shift = (val >> 10) & 0x1fU;
			uint32_t bit = (0x69696969U >> shift) & 1U;
			bit ^= (val >> 15) & 1U;
			val = (val << 1) | bit;
			counter -= level;
		}
		ChanBuf[ns] = (int16_t)val;
	}
	*pNoiseCount = counter;
	*pNoiseVal = val;
}

static int mix_adsr(struct aux_spu_ch *c, int ns_to)
{
	int32_t EnvelopeVol = c->adsr_env_vol;
	int ns = 0, val, rto, level;

	if (c->adsr_state == ADSR_RELEASE) {
		val = RateTableSub[c->adsr_release_rate * 4];
		if (c->adsr_release_exp) {
			for (; ns < ns_to; ns++) {
				EnvelopeVol += (int32_t)(((int64_t)val * EnvelopeVol) >> 31);
				if (EnvelopeVol <= 0) break;
				ChanBuf[ns] = (ChanBuf[ns] * (EnvelopeVol >> 21)) >> 10;
			}
		} else {
			for (; ns < ns_to; ns++) {
				EnvelopeVol += val;
				if (EnvelopeVol <= 0) break;
				ChanBuf[ns] = (ChanBuf[ns] * (EnvelopeVol >> 21)) >> 10;
			}
		}
		return ns;
	}

	switch (c->adsr_state) {
	case ADSR_ATTACK:
		rto = (c->adsr_attack_exp && EnvelopeVol >= 0x60000000) ? 8 : 0;
		val = RateTableAdd[c->adsr_attack_rate + rto];
		for (; ns < ns_to; ns++) {
			EnvelopeVol += val;
			if (EnvelopeVol < 0) break;
			ChanBuf[ns] = (ChanBuf[ns] * (EnvelopeVol >> 21)) >> 10;
		}
		if (EnvelopeVol < 0) {
			EnvelopeVol = 0x7fffffff;
			ns++;
			goto decay;
		}
		break;

	decay:
	case ADSR_DECAY:
		val = RateTableSub[c->adsr_decay_rate * 4];
		level = c->adsr_sustain_lvl;
		for (; ns < ns_to; ) {
			EnvelopeVol += (int32_t)(((int64_t)val * EnvelopeVol) >> 31);
			if (EnvelopeVol < 0) EnvelopeVol = 0;
			ChanBuf[ns] = (ChanBuf[ns] * (EnvelopeVol >> 21)) >> 10;
			ns++;
			if (((EnvelopeVol >> 27) & 0xf) <= level)
				goto sustain;
		}
		break;

	sustain:
	case ADSR_SUSTAIN:
		if (c->adsr_sustain_inc) {
			if (EnvelopeVol >= 0x7fff0000) {
				ns = ns_to;
				break;
			}
			rto = (c->adsr_sustain_exp && EnvelopeVol >= 0x60000000) ? 8 : 0;
			val = RateTableAdd[c->adsr_sustain_rate + rto];
			for (; ns < ns_to; ns++) {
				EnvelopeVol += val;
				if ((uint32_t)EnvelopeVol >= 0x7fe00000U) {
					ns = ns_to;
					break;
				}
				ChanBuf[ns] = (ChanBuf[ns] * (EnvelopeVol >> 21)) >> 10;
			}
		} else {
			val = RateTableSub[c->adsr_sustain_rate];
			if (c->adsr_sustain_exp) {
				for (; ns < ns_to; ns++) {
					EnvelopeVol += (int32_t)(((int64_t)val * EnvelopeVol) >> 31);
					if (EnvelopeVol < 0) break;
					ChanBuf[ns] = (ChanBuf[ns] * (EnvelopeVol >> 21)) >> 10;
				}
			} else {
				for (; ns < ns_to; ns++) {
					EnvelopeVol += val;
					if (EnvelopeVol < 0) break;
					ChanBuf[ns] = (ChanBuf[ns] * (EnvelopeVol >> 21)) >> 10;
				}
			}
		}
		break;
	}
	return ns;
}

static void process_spu_slot(struct aux_hybrid_sram *sram, struct aux_spu_slot *slot, uint32_t slot_idx)
{
	int ns_to = (int)slot->ns_to;
	int do_rvb = (int)slot->do_rvb;
	int interp = (int)slot->interp_mode;
	uint32_t mask;
	uint32_t decode_dirty = 0;
	int ch;

	if (ns_to <= 0 || ns_to > AUX_SPU_MAX_NS)
		return;

	zero_words(slot->SSumLR, (uint32_t)(ns_to * 2));
	if (do_rvb)
		zero_words(slot->RVB, (uint32_t)(ns_to * 2));

	mask = slot->channels_new & 0xffffffU;
	for (ch = 0; mask != 0; ch++, mask >>= 1) {
		if (mask & 1U)
			start_sound_sb(sram->SB + ch * AUX_SPU_SB_SIZE);
	}

	mask = slot->channels_on & 0xffffffU;
	for (ch = 0; mask != 0; ch++, mask >>= 1) {
		if (!(mask & 1U)) continue;

		struct aux_spu_ch *c = &slot->ch[ch];
		int32_t *SB = sram->SB + ch * AUX_SPU_SB_SIZE;
		int d = c->ns_to;
		if (d > ns_to) d = ns_to;

		if (c->flags & 1U) {
			do_lsfr_samples(d, slot->spu_ctrl, &sram->noise_count, &sram->noise_val);
		} else if (interp == 0) {
			do_samples_noint(slot->adpcm_blocks, c->blk_off, (uint32_t)c->blk_off + c->blk_cnt,
			                 d, SB, c->sinc, c->spos, c->sbpos);
		} else if (interp == 1) {
			do_samples_simple(slot->adpcm_blocks, c->blk_off, (uint32_t)c->blk_off + c->blk_cnt,
			                  d, SB, c->sinc, c->spos, c->sbpos);
		} else if (interp == 3) {
			do_samples_cubic(slot->adpcm_blocks, c->blk_off, (uint32_t)c->blk_off + c->blk_cnt,
			                 d, SB, c->sinc, c->spos, c->sbpos);
		} else {
			do_samples_gauss(slot->adpcm_blocks, c->blk_off, (uint32_t)c->blk_off + c->blk_cnt,
			                 d, SB, c->sinc, c->spos, c->sbpos);
		}

		d = mix_adsr(c, d);
		if (d < ns_to)
			zero_words(&ChanBuf[d], (uint32_t)(ns_to - d));

		if (ch == 1) {
			int16_t *dst = sram->decode_v1[slot_idx];
			for (int i = 0; i < ns_to; i++)
				dst[i] = (int16_t)ChanBuf[i];
			decode_dirty |= (1U << 1);
		} else if (ch == 3) {
			int16_t *dst = sram->decode_v3[slot_idx];
			for (int i = 0; i < ns_to; i++)
				dst[i] = (int16_t)ChanBuf[i];
			decode_dirty |= (1U << 3);
		}

		uint32_t lv_rv = ((uint32_t)(uint16_t)c->vol_l << 16) | (uint32_t)(uint16_t)c->vol_r;
		if ((c->flags & 2U) && do_rvb)
			mix_chan_rvb_mxu(slot->SSumLR, ChanBuf, ns_to, lv_rv, slot->RVB);
		else
			mix_chan_mxu(slot->SSumLR, ChanBuf, ns_to, lv_rv);
	}

	slot->decode_dirty_ch = decode_dirty;
}

/* ============================================================================
 * PART 2: PS1 MDEC Coprocessor (RLE + AAN 2D IDCT + YUV->RGB15/RGB24 in TCSM1)
 * Bit-exact to pcsx4all src/mdec.cpp!
 * ============================================================================ */

#define MDEC_DSIZE        8
#define MDEC_DSIZE2       64
#define MDEC_END_OF_DATA  0xfe00

#define MDEC_SCALE(x, n)  ((x) >> (n))
#define MDEC_SCALER(x, n) (((x) + ((1 << (n)) >> 1)) >> (n))

#define AAN_CONST_BITS    12
#define AAN_CONST_SIZE    24
#define AAN_CONST_SCALE   (AAN_CONST_SIZE - AAN_CONST_BITS)
#define AAN_EXTRA         12

#define FIX_1_082392200   MDEC_SCALER(18159528, AAN_CONST_SCALE)
#define FIX_1_414213562   MDEC_SCALER(23726566, AAN_CONST_SCALE)
#define FIX_1_847759065   MDEC_SCALER(31000253, AAN_CONST_SCALE)
#define FIX_2_613125930   MDEC_SCALER(43840978, AAN_CONST_SCALE)
#define MDEC_MULS(v, c)   (MDEC_SCALE((v) * (c), AAN_CONST_BITS))

#define RLE_RUN(a)        ((a) >> 10)
#define RLE_VAL(a)        (((int32_t)(a) << 22) >> 22)

static const uint8_t mdec_zscan[64] = {
	0 , 1 , 8 , 16, 9 , 2 , 3 , 10,
	17, 24, 32, 25, 18, 11, 4 , 5 ,
	12, 19, 26, 33, 40, 48, 41, 34,
	27, 20, 13, 6 , 7 , 14, 21, 28,
	35, 42, 49, 56, 57, 50, 43, 36,
	29, 22, 15, 23, 30, 37, 44, 51,
	58, 59, 52, 45, 38, 31, 39, 46,
	53, 60, 61, 54, 47, 55, 62, 63
};

static inline void mdec_fillcol(int32_t *blk, int32_t val)
{
	blk[0 * 8] = blk[1 * 8] = blk[2 * 8] = blk[3 * 8] =
	blk[4 * 8] = blk[5 * 8] = blk[6 * 8] = blk[7 * 8] = val;
}

static inline void mdec_fillrow(int32_t *blk, int32_t val)
{
	blk[0] = blk[1] = blk[2] = blk[3] =
	blk[4] = blk[5] = blk[6] = blk[7] = val;
}

static void mdec_idct(int32_t *block, int used_col)
{
	int32_t tmp0, tmp1, tmp2, tmp3, tmp4, tmp5, tmp6, tmp7;
	int32_t z5, z10, z11, z12, z13;
	int32_t *ptr;
	int i;

	if (used_col == -1) {
		int32_t v = block[0];
		for (i = 0; i < 64; i++) block[i] = v;
		return;
	}

	ptr = block;
	for (i = 0; i < 8; i++, ptr++) {
		if ((used_col & (1 << i)) == 0) {
			if (ptr[0]) {
				mdec_fillcol(ptr, ptr[0]);
				used_col |= (1 << i);
			}
			continue;
		}
		z10 = ptr[0] + ptr[32];
		z11 = ptr[0] - ptr[32];
		z13 = ptr[16] + ptr[48];
		z12 = MDEC_MULS(ptr[16] - ptr[48], FIX_1_414213562) - z13;

		tmp0 = z10 + z13;
		tmp3 = z10 - z13;
		tmp1 = z11 + z12;
		tmp2 = z11 - z12;

		z13 = ptr[24] + ptr[40];
		z10 = ptr[24] - ptr[40];
		z11 = ptr[8] + ptr[56];
		z12 = ptr[8] - ptr[56];

		tmp7 = z11 + z13;
		z5   = (z12 - z10) * FIX_1_847759065;
		tmp6 = MDEC_SCALE(z10 * FIX_2_613125930 + z5, AAN_CONST_BITS) - tmp7;
		tmp5 = MDEC_MULS(z11 - z13, FIX_1_414213562) - tmp6;
		tmp4 = MDEC_SCALE(z12 * FIX_1_082392200 - z5, AAN_CONST_BITS) + tmp5;

		ptr[0]  = tmp0 + tmp7;
		ptr[56] = tmp0 - tmp7;
		ptr[8]  = tmp1 + tmp6;
		ptr[48] = tmp1 - tmp6;
		ptr[16] = tmp2 + tmp5;
		ptr[40] = tmp2 - tmp5;
		ptr[32] = tmp3 + tmp4;
		ptr[24] = tmp3 - tmp4;
	}

	ptr = block;
	if (used_col == 1) {
		for (i = 0; i < 8; i++)
			mdec_fillrow(block + 8 * i, block[8 * i]);
	} else {
		for (i = 0; i < 8; i++, ptr += 8) {
			z10 = ptr[0] + ptr[4];
			z11 = ptr[0] - ptr[4];
			z13 = ptr[2] + ptr[6];
			z12 = MDEC_MULS(ptr[2] - ptr[6], FIX_1_414213562) - z13;

			tmp0 = z10 + z13;
			tmp3 = z10 - z13;
			tmp1 = z11 + z12;
			tmp2 = z11 - z12;

			z13 = ptr[3] + ptr[5];
			z10 = ptr[3] - ptr[5];
			z11 = ptr[1] + ptr[7];
			z12 = ptr[1] - ptr[7];

			tmp7 = z11 + z13;
			z5   = (z12 - z10) * FIX_1_847759065;
			tmp6 = MDEC_SCALE(z10 * FIX_2_613125930 + z5, AAN_CONST_BITS) - tmp7;
			tmp5 = MDEC_MULS(z11 - z13, FIX_1_414213562) - tmp6;
			tmp4 = MDEC_SCALE(z12 * FIX_1_082392200 - z5, AAN_CONST_BITS) + tmp5;

			ptr[0] = tmp0 + tmp7;
			ptr[7] = tmp0 - tmp7;
			ptr[1] = tmp1 + tmp6;
			ptr[6] = tmp1 - tmp6;
			ptr[2] = tmp2 + tmp5;
			ptr[5] = tmp2 - tmp5;
			ptr[4] = tmp3 + tmp4;
			ptr[3] = tmp3 - tmp4;
		}
	}
}

static uint32_t mdec_rl2blk(int32_t *blk, const uint16_t *rl_in, uint32_t pos, uint32_t max_words,
                            const int32_t *iq_uv, const int32_t *iq_y)
{
	int i, k, q_scale, used_col;
	uint32_t rl;
	const int32_t *iqtab;

	zero_words(blk, 6 * 64);
	iqtab = iq_uv;
	for (i = 0; i < 6; i++) {
		if (i == 2) iqtab = iq_y;
		rl = (pos < max_words) ? rl_in[pos++] : MDEC_END_OF_DATA;
		q_scale = (int)RLE_RUN(rl);
		blk[0] = MDEC_SCALER(iqtab[0] * RLE_VAL(rl), AAN_EXTRA - 3);
		for (k = 0, used_col = 0; ;) {
			rl = (pos < max_words) ? rl_in[pos++] : MDEC_END_OF_DATA;
			if (rl == MDEC_END_OF_DATA) break;
			k += (int)RLE_RUN(rl) + 1;
			if (k > 63) break;
			uint8_t z = mdec_zscan[k];
			blk[z] = MDEC_SCALER(RLE_VAL(rl) * iqtab[k] * q_scale, AAN_EXTRA);
			if (z > 7) used_col |= 1 << (z & 7);
		}
		if (k == 0) used_col = -1;
		mdec_idct(blk, used_col);
		blk += 64;
	}
	return pos;
}

static inline int32_t clamp5_scale(int32_t a)
{
	int32_t c = MDEC_SCALER(a, 23);
	if (c < -16) return 0;
	if (c > 15) return 31;
	return c + 16;
}

static inline uint8_t clamp8_scale(int32_t a)
{
	int32_t c = MDEC_SCALER(a, 20);
	if (c < -128) return 0;
	if (c > 127) return 255;
	return (uint8_t)(c + 128);
}

static inline int32_t clamp5_raw(int32_t c)
{
	if (c < -16) return 0;
	if (c > 15) return 31;
	return c + 16;
}

static inline uint8_t clamp8_raw(int32_t c)
{
	if (c < -128) return 0;
	if (c > 127) return 255;
	return (uint8_t)(c + 128);
}

static inline void putquadrgb15(uint16_t *image, const int32_t *Yblk, int32_t Cr, int32_t Cb, uint16_t A)
{
	int32_t R = 1434 * Cr;
	int32_t G = -351 * Cb - 728 * Cr;
	int32_t B = 1807 * Cb;
	int32_t Y;

	Y = Yblk[0] << 10;
	image[0]  = (uint16_t)(A | (clamp5_scale(Y + B) << 10) | (clamp5_scale(Y + G) << 5) | clamp5_scale(Y + R));
	Y = Yblk[1] << 10;
	image[1]  = (uint16_t)(A | (clamp5_scale(Y + B) << 10) | (clamp5_scale(Y + G) << 5) | clamp5_scale(Y + R));
	Y = Yblk[8] << 10;
	image[16] = (uint16_t)(A | (clamp5_scale(Y + B) << 10) | (clamp5_scale(Y + G) << 5) | clamp5_scale(Y + R));
	Y = Yblk[9] << 10;
	image[17] = (uint16_t)(A | (clamp5_scale(Y + B) << 10) | (clamp5_scale(Y + G) << 5) | clamp5_scale(Y + R));
}

static void mdec_yuv2rgb15(const int32_t *blk, uint16_t *image, int is_bw, uint16_t A)
{
	int x, y;
	const int32_t *Yblk = blk + 128;
	const int32_t *Crblk = blk;
	const int32_t *Cbblk = blk + 64;

	if (!is_bw) {
		for (y = 0; y < 16; y += 2, Crblk += 4, Cbblk += 4, Yblk += 8, image += 24) {
			if (y == 8) Yblk += 64;
			for (x = 0; x < 4; x++, image += 2, Crblk++, Cbblk++, Yblk += 2) {
				putquadrgb15(image, Yblk, *Crblk, *Cbblk, A);
				putquadrgb15(image + 8, Yblk + 64, *(Crblk + 4), *(Cbblk + 4), A);
			}
		}
	} else {
		for (y = 0; y < 16; y++, Yblk += 8, image += 16) {
			if (y == 8) Yblk += 64;
			for (x = 0; x < 8; x++) {
				image[x]     = (uint16_t)((clamp5_raw(Yblk[x] >> 3) * 0x421) | A);
				image[x + 8] = (uint16_t)((clamp5_raw(Yblk[x + 64] >> 3) * 0x421) | A);
			}
		}
	}
}

static inline void putquadrgb24(uint8_t *image, const int32_t *Yblk, int32_t Cr, int32_t Cb)
{
	int32_t R = 1434 * Cr;
	int32_t G = -351 * Cb - 728 * Cr;
	int32_t B = 1807 * Cb;
	int32_t Y;

	Y = Yblk[0] << 10;
	image[0]  = clamp8_scale(Y + R);
	image[1]  = clamp8_scale(Y + G);
	image[2]  = clamp8_scale(Y + B);
	Y = Yblk[1] << 10;
	image[3]  = clamp8_scale(Y + R);
	image[4]  = clamp8_scale(Y + G);
	image[5]  = clamp8_scale(Y + B);
	Y = Yblk[8] << 10;
	image[48] = clamp8_scale(Y + R);
	image[49] = clamp8_scale(Y + G);
	image[50] = clamp8_scale(Y + B);
	Y = Yblk[9] << 10;
	image[51] = clamp8_scale(Y + R);
	image[52] = clamp8_scale(Y + G);
	image[53] = clamp8_scale(Y + B);
}

static void mdec_yuv2rgb24(const int32_t *blk, uint8_t *image, int is_bw)
{
	int x, y;
	const int32_t *Yblk = blk + 128;
	const int32_t *Crblk = blk;
	const int32_t *Cbblk = blk + 64;

	if (!is_bw) {
		for (y = 0; y < 16; y += 2, Crblk += 4, Cbblk += 4, Yblk += 8, image += 8 * 3 * 3) {
			if (y == 8) Yblk += 64;
			for (x = 0; x < 4; x++, image += 6, Crblk++, Cbblk++, Yblk += 2) {
				putquadrgb24(image, Yblk, *Crblk, *Cbblk);
				putquadrgb24(image + 8 * 3, Yblk + 64, *(Crblk + 4), *(Cbblk + 4));
			}
		}
	} else {
		for (y = 0; y < 16; y++, Yblk += 8, image += 16 * 3) {
			if (y == 8) Yblk += 64;
			for (x = 0; x < 8; x++) {
				uint8_t y0 = clamp8_raw(Yblk[x]);
				uint8_t y1 = clamp8_raw(Yblk[x + 64]);
				image[x * 3 + 0] = y0; image[x * 3 + 1] = y0; image[x * 3 + 2] = y0;
				image[(x + 8) * 3 + 0] = y1; image[(x + 8) * 3 + 1] = y1; image[(x + 8) * 3 + 2] = y1;
			}
		}
	}
}

static void process_mdec_slot(struct aux_hybrid_sram *sram, struct aux_mdec_slot *slot)
{
	uint32_t n = slot->n_blocks;
	uint32_t flags = slot->flags;
	uint32_t max_w = slot->rl_max_words;
	uint32_t pos = 0;
	int is_rgb15 = (flags & AUX_MDEC_FLAG_RGB15) ? 1 : 0;
	int is_bw    = (flags & AUX_MDEC_FLAG_BW) ? 1 : 0;
	uint16_t A   = (flags & AUX_MDEC_FLAG_STP) ? 0x8000U : 0U;
	uint32_t max_n = is_rgb15 ? (AUX_MDEC_MAX_OUT / 512U) : (AUX_MDEC_MAX_OUT / 768U);
	uint8_t *dst = slot->out_px;
	uint32_t i;

	if (n > max_n) n = max_n;
	if (max_w > AUX_MDEC_MAX_RL) max_w = AUX_MDEC_MAX_RL;

	for (i = 0; i < n; i++) {
		pos = mdec_rl2blk(MdecBlk, slot->rl_in, pos, max_w, sram->iq_uv, sram->iq_y);
		if (is_rgb15) {
			mdec_yuv2rgb15(MdecBlk, (uint16_t *)dst, is_bw, A);
			dst += 512;
		} else {
			mdec_yuv2rgb24(MdecBlk, dst, is_bw);
			dst += 768;
		}
	}

	slot->rl_consumed = pos;
	slot->blocks_done = n;
}

/* ============================================================================
 * AUX Main Unified Command Ring Loop (TCSM0 Slot 0 + Upper TCSM1 Slot 1)
 * ============================================================================ */

static void init_inv_tab(uint32_t *tab)
{
	uint32_t d;
	tab[0] = 0U;
	tab[1] = 0x40000000U;
	for (d = 2U; d < 256U; d++)
		tab[d] = 0x40000000U / d;
}

/* Called both from aux_main() AND preemptively between GPU bands (~0.5ms granularity!)
 * so SPU/MDEC NEVER stall behind an in-flight GPU job! (TCSM0 & TCSM1 are 100% disjoint) */
void aux_service_spu_mdec(struct aux_hybrid_sram *sram)
{
	union aux_hybrid_slot *slot0 = (union aux_hybrid_slot *)AUX_HYB_SLOT0_ADDR;
	uint32_t done = sram->spu_done;
	uint32_t target = sram->spu_submit;
	while (done != target) {
		uint32_t cmd = sram->spu_cmd[done & 1U];
		if (cmd == AUX_CMD_SPU0) {
			process_spu_slot(sram, &slot0->spu[0].s, 0U);
			sram->spu_jobs++;
		} else if (cmd == AUX_CMD_SPU1) {
			process_spu_slot(sram, &slot0->spu[1].s, 1U);
			sram->spu_jobs++;
		} else if (cmd == AUX_CMD_MDEC) {
			process_mdec_slot(sram, &slot0->mdec);
			sram->mdec_jobs++;
		}
		done++;
		sram->spu_done = done;
		{
			uint32_t td = done + sram->gpu_done;
			sram->total_done = td;
			sram->jobs_done = td;
		}
		target = sram->spu_submit;
	}
}

void aux_main(void)
{
	struct aux_hybrid_sram *sram = (struct aux_hybrid_sram *)AUX_HYB_SRAM_ADDR;

	init_adsr_tables();
	init_inv_tab(sram->inv_tab);

	sram->total_done = 0;
	sram->spu_done = 0;
	sram->gpu_done = 0;
	sram->jobs_done = 0;
	sram->spu_jobs = 0;
	sram->mdec_jobs = 0;
	sram->gpu_jobs = 0;
	sram->magic = AUX_HYBRID_MAGIC;

	for (;;) {
		if (sram->spu_done != sram->spu_submit)
			aux_service_spu_mdec(sram);
		if (sram->gpu_done != sram->gpu_submit) {
			process_gpu_job(sram);
			sram->gpu_jobs++;
			uint32_t gd = sram->gpu_done + 1U;
			sram->gpu_done = gd;
			uint32_t td = sram->spu_done + gd;
			sram->total_done = td;
			sram->jobs_done = td;
		}
	}
}
