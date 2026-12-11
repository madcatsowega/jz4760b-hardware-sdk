#include <stdint.h>
#include "pcsx_spu_proto.h"

/* Include exact PS1 Gaussian interpolation table from spu_pcsxrearmed */
#include "/home/sean/retrofw-emulators/pcsx4all/src/spu/spu_pcsxrearmed/gauss_i.h"

/* Reuse our verified MXU SIMD mixing kernels directly on the 339 MHz AUX core! */
extern void mix_chan_mxu(int *SSumLR, const int *ChanBuf, int count, unsigned int lv_rv);
extern void mix_chan_rvb_mxu(int *SSumLR, const int *ChanBuf, int count, unsigned int lv_rv, int *rvb);

#define ADSR_ATTACK   0
#define ADSR_DECAY    1
#define ADSR_SUSTAIN  2
#define ADSR_RELEASE  3

static int32_t RateTableAdd[128];
static int32_t RateTableSub[128];
static int32_t ChanBuf[AUX_SPU_MAX_NS];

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
		int vl = (spos >> 6) & ~3;
		int gpos = SB[28];
		int32_t vr = (gauss[vl] * (int32_t)gval0) & ~2047;
		vr += (gauss[vl + 1] * gval(1)) & ~2047;
		vr += (gauss[vl + 2] * gval(2)) & ~2047;
		vr += (gauss[vl + 3] * gval(3)) & ~2047;
		ChanBuf[ns] = vr >> 11;
	}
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

static void process_slot(struct aux_spu_sram *sram, struct aux_spu_slot *slot, uint32_t slot_idx)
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

void aux_main(void)
{
	struct aux_spu_sram *sram = (struct aux_spu_sram *)AUX_SPU_SRAM_ADDR;
	struct aux_spu_slot *slots[2] = {
		(struct aux_spu_slot *)AUX_SPU_SLOT0_ADDR,
		(struct aux_spu_slot *)AUX_SPU_SLOT1_ADDR,
	};
	uint32_t done = 0;

	init_adsr_tables();

	sram->done_seq = 0;
	sram->jobs_done = 0;
	sram->magic = AUX_SPU_MAGIC;

	for (;;) {
		uint32_t target = sram->submit_seq;
		while (done != target) {
			uint32_t idx = done & 1U;
			process_slot(sram, slots[idx], idx);
			done++;
			sram->jobs_done = done;
			sram->done_seq = done;
			target = sram->submit_seq;
		}
	}
}
