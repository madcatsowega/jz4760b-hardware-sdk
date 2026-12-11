#include <stdint.h>
#include "aux_audio_proto.h"

/* Reuse verified MXU SIMD saturation/pack kernel (S32MIN/S32MAX/S32SFL/S32SDI) */
extern void finish_samples_mxu(int *SSumLR, short *pS, int ns_to);

#define SOUNDOFF_LEVEL 1024

static inline int32_t sat16(int32_t v)
{
	if (v < -32767) return -32767;
	if (v >  32767) return  32767;
	return v;
}

static inline int32_t sine_lookup(const int16_t *sine_q, uint32_t p)
{
	p &= 4095U;
	if (p < 1024U)
		return (int32_t)sine_q[p];
	if (p < 2048U)
		return (int32_t)sine_q[2048U - p];
	if (p < 3072U)
		return -(int32_t)sine_q[p - 2048U];
	return -(int32_t)sine_q[4096U - p];
}

static inline int32_t vib_lookup(const int32_t *vib_tbl, int32_t x)
{
	/* x is in [-8192, +8191]; map to [0, 16383] -> 256 segments of width 64 */
	int32_t u = x + 8192;
	if (u <= 0) return vib_tbl[0];
	if (u >= 16384) return vib_tbl[256];
	uint32_t idx = (uint32_t)u >> 6;
	int32_t frac = u & 63;
	int32_t a = vib_tbl[idx];
	int32_t b = vib_tbl[idx + 1];
	return a + (((b - a) * frac) >> 6);
}

static inline uint32_t log_lookup(const uint16_t *log_tbl, uint32_t x)
{
	if (x >= 4096U)
		x = 4095U;
	return (uint32_t)log_tbl[x];
}

static __attribute__((noinline)) int32_t eg_get_next(struct aux_fm_op *op, const uint16_t *log_tbl)
{
	uint32_t cur = op->eg_current;
	switch (op->eg_state) {
	case AUX_EG_ATTACK:
		if (cur < op->fTL) {
			cur += op->fAR;
			op->eg_current = cur;
			return (int32_t)cur;
		}
		op->eg_current = op->fTL_log;
		op->eg_state = AUX_EG_DECAY;
		return (int32_t)op->fTL;

	case AUX_EG_DECAY:
		if (cur > op->fSS) {
			cur -= op->fDR;
			op->eg_current = cur;
			return (int32_t)log_lookup(log_tbl, cur >> 16);
		}
		cur = op->fSL;
		op->eg_current = cur;
		op->eg_state = AUX_EG_SUSTAIN;
		return (int32_t)log_lookup(log_tbl, cur >> 16);

	case AUX_EG_SUSTAIN:
		if (cur > op->fSR) {
			cur -= op->fSR;
			op->eg_current = cur;
			int32_t n = (int32_t)log_lookup(log_tbl, cur >> 16);
			if (n > 1)
				return n;
		}
		op->eg_state = AUX_EG_FINISHED;
		return 0;

	case AUX_EG_ATTACK_RELEASE:
		if (cur < op->fTL) {
			cur += op->fAR;
			op->eg_current = cur;
			return (int32_t)cur;
		}
		op->eg_current = op->fTL_log;
		op->eg_state = AUX_EG_DECAY_RELEASE;
		return (int32_t)op->fTL;

	case AUX_EG_DECAY_RELEASE:
		if (cur > op->fDSS) {
			cur -= op->fDRR;
			op->eg_current = cur;
			return (int32_t)log_lookup(log_tbl, cur >> 16);
		}
		cur = op->fSL;
		op->eg_current = cur;
		op->eg_state = AUX_EG_RELEASE;
		return (int32_t)log_lookup(log_tbl, cur >> 16);

	case AUX_EG_RELEASE:
		if (cur > op->fRR) {
			cur -= op->fRR;
			op->eg_current = cur;
			int32_t n = (int32_t)log_lookup(log_tbl, cur >> 16);
			if (n > SOUNDOFF_LEVEL)
				return n;
			op->eg_state = AUX_EG_SOUNDOFF;
			return n;
		}
		op->eg_state = AUX_EG_FINISHED;
		return 0;

	case AUX_EG_SOUNDOFF:
		if (cur > op->fOR) {
			cur -= op->fOR;
			op->eg_current = cur;
			int32_t n = (int32_t)log_lookup(log_tbl, cur >> 16);
			if (n > 1)
				return n;
		}
		op->eg_state = AUX_EG_FINISHED;
		return 0;

	default:
		return 0;
	}
}

static __attribute__((noinline)) int32_t op_next_0(struct aux_fm_op *op, const int16_t *sq, const uint16_t *lt)
{
	op->swg_pos += op->swg_step;
	int32_t s = sine_lookup(sq, op->swg_pos >> 15);
	return (s * eg_get_next(op, lt)) >> 15;
}

static __attribute__((noinline)) int32_t op_next_m(struct aux_fm_op *op, int32_t mod, const int16_t *sq, const uint16_t *lt)
{
	op->swg_pos += op->swg_step;
	uint32_t p = (op->swg_pos >> 15) + (uint32_t)(mod / 16);
	int32_t s = sine_lookup(sq, p);
	return (s * eg_get_next(op, lt)) >> 15;
}

static __attribute__((noinline)) int32_t op_next_am(struct aux_fm_op *op, int32_t ams, int32_t mod, const int16_t *sq, const uint16_t *lt)
{
	op->swg_pos += op->swg_step;
	uint32_t p = (op->swg_pos >> 15) + (uint32_t)(mod / 16);
	int32_t s = sine_lookup(sq, p);
	int32_t v = (s * eg_get_next(op, lt)) >> 15;
	return (v * (ams * op->ams_factor + op->ams_bias)) >> 15;
}

static int fm_voice_is_finished(const struct aux_fm_voice *v)
{
	int f0 = (v->op[0].eg_state == AUX_EG_FINISHED);
	int f1 = (v->op[1].eg_state == AUX_EG_FINISHED);
	int f2 = (v->op[2].eg_state == AUX_EG_FINISHED);
	int f3 = (v->op[3].eg_state == AUX_EG_FINISHED);
	switch (v->alg) {
	case 0:
	case 1:
	case 2:
	case 3:  return f3;
	case 4:  return f1 && f3;
	case 5:
	case 6:  return f1 && f2 && f3;
	case 7:  return f0 && f1 && f2 && f3;
	default: return 1;
	}
}

static void render_fm_voice(struct aux_fm_voice *v, int32_t *mix_lr, uint32_t n_frames,
                            const struct aux_audio_sram *sram)
{
	const int16_t  *sq = sram->sine_q;
	const uint16_t *lt = sram->log_tbl;
	const int32_t  *vt = sram->vib_tbl;
	struct aux_fm_op *o1 = &v->op[0];
	struct aux_fm_op *o2 = &v->op[1];
	struct aux_fm_op *o3 = &v->op[2];
	struct aux_fm_op *o4 = &v->op[3];
	int32_t left = v->left;
	int32_t right = v->right;
	int32_t vib_d = v->vibrato_depth;
	int32_t trm_d = v->tremolo_depth;
	int32_t fb_shift = (int32_t)v->fb;
	int32_t alg = (int32_t)v->alg;
	int32_t ams_en = (int32_t)v->ams_enable;
	int32_t fb_val = v->feedback;

	for (uint32_t i = 0; i < n_frames; i++) {
		if (vib_d) {
			v->vib_pos += v->vib_step;
			int32_t vs = sine_lookup(sq, v->vib_pos >> 15);
			int32_t x = (vs * vib_d) >> 15;
			int32_t mod = vib_lookup(vt, x);
			o1->swg_pos += (uint32_t)(int32_t)(((int64_t)(uint32_t)o1->swg_step * mod) >> 16);
			o2->swg_pos += (uint32_t)(int32_t)(((int64_t)(uint32_t)o2->swg_step * mod) >> 16);
			o3->swg_pos += (uint32_t)(int32_t)(((int64_t)(uint32_t)o3->swg_step * mod) >> 16);
			o4->swg_pos += (uint32_t)(int32_t)(((int64_t)(uint32_t)o4->swg_step * mod) >> 16);
		}

		int32_t fb_in = (fb_val << 1) >> fb_shift;
		int32_t ret;

		if (ams_en) {
			v->ams_pos += v->ams_step;
			int32_t ams = sine_lookup(sq, v->ams_pos >> 15) >> 7;
			switch (alg) {
			case 0:
				fb_val = op_next_am(o1, ams, fb_in, sq, lt);
				ret = op_next_am(o4, ams, op_next_am(o3, ams, op_next_am(o2, ams, fb_val, sq, lt), sq, lt), sq, lt);
				break;
			case 1:
				fb_val = op_next_am(o1, ams, fb_in, sq, lt);
				ret = op_next_am(o4, ams, op_next_am(o3, ams, op_next_am(o2, ams, 0, sq, lt) + fb_val, sq, lt), sq, lt);
				break;
			case 2:
				fb_val = op_next_am(o1, ams, fb_in, sq, lt);
				ret = op_next_am(o4, ams, op_next_am(o3, ams, op_next_am(o2, ams, 0, sq, lt), sq, lt) + fb_val, sq, lt);
				break;
			case 3:
				fb_val = op_next_am(o1, ams, fb_in, sq, lt);
				ret = op_next_am(o4, ams, op_next_am(o3, ams, 0, sq, lt) + op_next_am(o2, ams, fb_val, sq, lt), sq, lt);
				break;
			case 4:
				fb_val = op_next_am(o1, ams, fb_in, sq, lt);
				ret = op_next_am(o4, ams, op_next_am(o3, ams, 0, sq, lt), sq, lt) + op_next_am(o2, ams, fb_val, sq, lt);
				break;
			case 5:
				fb_val = op_next_am(o1, ams, fb_in, sq, lt);
				ret = op_next_am(o4, ams, fb_val, sq, lt) + op_next_am(o3, ams, fb_val, sq, lt) + op_next_am(o2, ams, fb_val, sq, lt);
				break;
			case 6:
				fb_val = op_next_am(o1, ams, fb_in, sq, lt);
				ret = op_next_am(o4, ams, 0, sq, lt) + op_next_am(o3, ams, 0, sq, lt) + op_next_am(o2, ams, fb_val, sq, lt);
				break;
			default:
				fb_val = op_next_am(o1, ams, fb_in, sq, lt);
				ret = op_next_am(o4, ams, 0, sq, lt) + op_next_am(o3, ams, 0, sq, lt) + op_next_am(o2, ams, 0, sq, lt) + fb_val;
				break;
			}
		} else {
			switch (alg) {
			case 0:
				fb_val = op_next_m(o1, fb_in, sq, lt);
				ret = op_next_m(o4, op_next_m(o3, op_next_m(o2, fb_val, sq, lt), sq, lt), sq, lt);
				break;
			case 1:
				fb_val = op_next_m(o1, fb_in, sq, lt);
				ret = op_next_m(o4, op_next_m(o3, op_next_0(o2, sq, lt) + fb_val, sq, lt), sq, lt);
				break;
			case 2:
				fb_val = op_next_m(o1, fb_in, sq, lt);
				ret = op_next_m(o4, op_next_m(o3, op_next_0(o2, sq, lt), sq, lt) + fb_val, sq, lt);
				break;
			case 3:
				fb_val = op_next_m(o1, fb_in, sq, lt);
				ret = op_next_m(o4, op_next_0(o3, sq, lt) + op_next_m(o2, fb_val, sq, lt), sq, lt);
				break;
			case 4:
				fb_val = op_next_m(o1, fb_in, sq, lt);
				ret = op_next_m(o4, op_next_0(o3, sq, lt), sq, lt) + op_next_m(o2, fb_val, sq, lt);
				break;
			case 5:
				fb_val = op_next_m(o1, fb_in, sq, lt);
				ret = op_next_m(o4, fb_val, sq, lt) + op_next_m(o3, fb_val, sq, lt) + op_next_m(o2, fb_val, sq, lt);
				break;
			case 6:
				fb_val = op_next_m(o1, fb_in, sq, lt);
				ret = op_next_0(o4, sq, lt) + op_next_0(o3, sq, lt) + op_next_m(o2, fb_val, sq, lt);
				break;
			default:
				fb_val = op_next_m(o1, fb_in, sq, lt);
				ret = op_next_0(o4, sq, lt) + op_next_0(o3, sq, lt) + op_next_0(o2, sq, lt) + fb_val;
				break;
			}
		}

		if (trm_d) {
			v->trm_pos += v->trm_step;
			int32_t ts = sine_lookup(sq, v->trm_pos >> 15);
			int32_t x = 4096 - (((ts + 32768) * trm_d) >> 11);
			ret = (ret * x) >> 12;
		}

		mix_lr[i * 2 + 0] += (ret * left) >> 14;
		mix_lr[i * 2 + 1] += (ret * right) >> 14;
	}

	v->feedback = fb_val;
}

static void saturate_output(struct aux_audio_bank *bank, struct aux_audio_buf *buf)
{
	uint32_t n = bank->n_frames;
	if (n > AUX_AUD_MAX_FRAMES)
		n = AUX_AUD_MAX_FRAMES;
	if (bank->flags & AUX_AUD_FLAG_SOFT_LIM) {
		/* Dynamic range soft limiter matching EasyRPG GenericAudio (threshold = 0.8) */
		int32_t scale = bank->soft_lim_scale; /* Q15: ((0.2 / (total_vol - 0.8)) * 32768) */
		uint32_t n2 = n << 1;
		for (uint32_t i = 0; i < n2; i++) {
			int32_t v = buf->mix_lr[i];
			buf->mix_lr[i] = 0;
			int32_t neg = (v < 0);
			int32_t a = neg ? -v : v;
			if (a > 26214) {
				a = 26214 + (((a - 26214) * scale) >> 15);
				if (a > 32767) a = 32767;
			}
			buf->out_pcm[i] = (int16_t)(neg ? -a : a);
		}
	} else {
		/* Blazing-fast MXU SIMD clamp + pack + zero mix_lr */
		finish_samples_mxu((int *)buf->mix_lr, (short *)buf->out_pcm, (int)n);
	}
}

static void handle_mix_s16(struct aux_audio_bank *bank, struct aux_audio_buf *buf)
{
	uint32_t n = bank->n_frames;
	int32_t gl = bank->gain_l;
	int32_t gr = bank->gain_r;
	if (bank->flags & AUX_AUD_FLAG_MONO_IN) {
		for (uint32_t i = 0; i < n; i++) {
			int32_t s = (int32_t)buf->in_pcm[i];
			buf->mix_lr[i * 2 + 0] += (s * gl) >> 14;
			buf->mix_lr[i * 2 + 1] += (s * gr) >> 14;
		}
	} else {
		for (uint32_t i = 0; i < n; i++) {
			buf->mix_lr[i * 2 + 0] += ((int32_t)buf->in_pcm[i * 2 + 0] * gl) >> 14;
			buf->mix_lr[i * 2 + 1] += ((int32_t)buf->in_pcm[i * 2 + 1] * gr) >> 14;
		}
	}
}

static void handle_resample(struct aux_audio_bank *bank, struct aux_audio_buf *buf)
{
	uint32_t n = bank->n_frames;
	uint32_t in_max = bank->in_frames > 0 ? (bank->in_frames - 1U) : 0U;
	uint32_t pos = bank->resamp_pos;
	uint32_t step = bank->resamp_step;
	int32_t gl = bank->gain_l;
	int32_t gr = bank->gain_r;
	int mono = (bank->flags & AUX_AUD_FLAG_MONO_IN) ? 1 : 0;

	for (uint32_t i = 0; i < n; i++) {
		uint32_t idx = pos >> 16;
		uint32_t frac = pos & 0xFFFFU;
		if (idx > in_max) idx = in_max;
		uint32_t idx1 = (idx < in_max) ? (idx + 1U) : idx;
		if (mono) {
			int32_t s0 = buf->in_pcm[idx];
			int32_t s1 = buf->in_pcm[idx1];
			int32_t s = s0 + (((s1 - s0) * (int32_t)frac) >> 16);
			buf->mix_lr[i * 2 + 0] += (s * gl) >> 14;
			buf->mix_lr[i * 2 + 1] += (s * gr) >> 14;
		} else {
			int32_t l0 = buf->in_pcm[idx * 2 + 0], r0 = buf->in_pcm[idx * 2 + 1];
			int32_t l1 = buf->in_pcm[idx1 * 2 + 0], r1 = buf->in_pcm[idx1 * 2 + 1];
			int32_t l = l0 + (((l1 - l0) * (int32_t)frac) >> 16);
			int32_t r = r0 + (((r1 - r0) * (int32_t)frac) >> 16);
			buf->mix_lr[i * 2 + 0] += (l * gl) >> 14;
			buf->mix_lr[i * 2 + 1] += (r * gr) >> 14;
		}
		pos += step;
	}
	bank->resamp_pos = pos;
}

void aux_main(void)
{
	struct aux_audio_sram *sram = (struct aux_audio_sram *)AUX_AUD_SRAM_ADDR;
	struct aux_audio_bank *bank = (struct aux_audio_bank *)AUX_AUD_BANK_ADDR;
	struct aux_audio_buf  *buf  = (struct aux_audio_buf  *)AUX_AUD_BUF_ADDR;
	uint32_t done = 0;

	sram->done_seq = 0;
	sram->jobs_done = 0;
	sram->magic = AUX_AUD_MAGIC;

	for (;;) {
		uint32_t target = sram->submit_seq;
		while (done != target) {
			uint32_t n = bank->n_frames;
			if (n > AUX_AUD_MAX_FRAMES)
				n = AUX_AUD_MAX_FRAMES;

			if (bank->flags & AUX_AUD_FLAG_CLEAR_MIX) {
				uint32_t n2 = n << 1;
				for (uint32_t i = 0; i < n2; i++)
					buf->mix_lr[i] = 0;
			}

			switch (bank->op) {
			case AUX_AUD_OP_FMMIDI: {
				uint32_t fin_lo = 0, fin_hi = 0;
				uint32_t m_lo = bank->voice_mask_lo;
				for (uint32_t vi = 0; m_lo != 0; vi++, m_lo >>= 1) {
					if (m_lo & 1U) {
						struct aux_fm_voice *v = &bank->voices[vi];
						render_fm_voice(v, buf->mix_lr, n, sram);
						if (fm_voice_is_finished(v)) {
							v->active = 0;
							fin_lo |= (1U << vi);
						}
					}
				}
				uint32_t m_hi = bank->voice_mask_hi & 0xFFU;
				for (uint32_t vi = 0; m_hi != 0; vi++, m_hi >>= 1) {
					if (m_hi & 1U) {
						struct aux_fm_voice *v = &bank->voices[32U + vi];
						render_fm_voice(v, buf->mix_lr, n, sram);
						if (fm_voice_is_finished(v)) {
							v->active = 0;
							fin_hi |= (1U << vi);
						}
					}
				}
				bank->finished_mask_lo = fin_lo;
				bank->finished_mask_hi = fin_hi;
				break;
			}
			case AUX_AUD_OP_MIX_S16:
				handle_mix_s16(bank, buf);
				break;
			case AUX_AUD_OP_RESAMPLE:
				handle_resample(bank, buf);
				break;
			case AUX_AUD_OP_SATURATE:
				saturate_output(bank, buf);
				break;
			default:
				break;
			}

			if ((bank->flags & AUX_AUD_FLAG_SATURATE) && bank->op != AUX_AUD_OP_SATURATE)
				saturate_output(bank, buf);

			done++;
			sram->jobs_done = done;
			sram->done_seq = done;
			target = sram->submit_seq;
		}
	}
}
