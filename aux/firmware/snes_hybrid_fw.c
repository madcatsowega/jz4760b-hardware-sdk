#include <stdint.h>
#include "snes_hybrid_proto.h"

/* Compile-time guarantees: SRAM struct leaves >= 2.9 KB stack, TCSM0 exact 16 KB, Meta <= 64 KB */
_Static_assert(sizeof(struct aux_snes_hybrid_sram) <= 0x2480U, "aux_snes_hybrid_sram overlaps SRAM stack");
_Static_assert(sizeof(struct aux_snes_tcsm0) == 16384U, "aux_snes_tcsm0 must equal 16 KB TCSM0");
_Static_assert(sizeof(struct aux_snes_ppu_band) == 64U, "aux_snes_ppu_band must be 64 bytes");
_Static_assert(sizeof(struct aux_snes_ppu_meta) <= 65536U, "aux_snes_ppu_meta must fit in 64 KB");

/* Reuse PocketSNES+'s verified MXU SIMD mixing & 8-tap Echo FIR kernels on AUX! */
extern void snes_mix_noecho_mxu(const int *mbuf, short *out, int sample_count, int mvol0, int mvol1);
extern void snes_mix_echo_nofir_mxu(const int *mbuf, const int *ebuf, int *echo, short *out, int count, const int *params);
extern void snes_mix_echo_fir_stereo_mxu(const int *mbuf, const int *ebuf, int *echo, short *out, int count, int *win, const int *taps8, const int *params5);
extern void snes_mix_echo_fir_mono_mxu(const int *mbuf, const int *ebuf, int *echo, short *out, int count, int *win, const int *taps8, const int *params5);

/* Dual-Core DMAGP1 S-PPU half-screen rasterizer (upper 12 KB TCSM1 Arena) */
extern void process_snes_ppu_job(struct aux_snes_hybrid_sram *sram);

#define FIXED_POINT            0x10000U
#define FIXED_POINT_REMAINDER  0x0FFFFU
#define FIXED_POINT_SHIFT      16
#define ENVX_SHIFT             24
#define MAX_ENVELOPE_HEIGHT    127
#define SOUND_DECODE_LENGTH    16
#define LAST_SAMPLE            0x00FFFFFFU

enum {
	SOUND_SILENT = 0,
	SOUND_ATTACK,
	SOUND_DECAY,
	SOUND_SUSTAIN,
	SOUND_RELEASE,
	SOUND_GAIN,
	SOUND_INCREASE_LINEAR,
	SOUND_INCREASE_BENT_LINE,
	SOUND_DECREASE_LINEAR,
	SOUND_DECREASE_EXPONENTIAL
};

/* Zero-wait-state S-DSP scratch & Gaussian table live in 12 KB SRAM (0x132D0000) to keep low TCSM1 free for code! */
#define MixBuffer  (((struct aux_snes_hybrid_sram *)AUX_SNES_SRAM_ADDR)->MixBuffer)
#define EchoBuffer (((struct aux_snes_hybrid_sram *)AUX_SNES_SRAM_ADDR)->EchoBuffer)
#define FirWin     (((struct aux_snes_hybrid_sram *)AUX_SNES_SRAM_ADDR)->FirWin)
#define gauss      (((struct aux_snes_hybrid_sram *)AUX_SNES_SRAM_ADDR)->gauss)

static inline int32_t clip16(int32_t v)
{
	if (v < -32768) return -32768;
	if (v >  32767) return  32767;
	return v;
}

static inline void zero_words(int32_t *dst, uint32_t count)
{
	while (count--)
		*dst++ = 0;
}

static void decode_brr_block(const uint8_t *src, int16_t *decoded, int32_t *previous,
                             uint8_t *out_last, uint8_t *out_loop)
{
	uint8_t hdr = src[0];
	uint32_t shift = (hdr >> 4) & 0x0FU;
	uint32_t invalid = (shift >= 0x0DU) ? 1U : 0U;
	uint32_t filter = hdr & 0x0CU;
	int32_t prev0 = previous[0];
	int32_t prev1 = previous[1];
	int16_t *raw = decoded;
	const int8_t *comp = (const int8_t *)(src + 1);

	*out_last = (uint8_t)(hdr & 1U);
	if (hdr & 1U)
		*out_loop = (uint8_t)((hdr & 2U) ? 1U : 0U);

	for (int i = 0; i < 8; i++) {
		int32_t b = (int32_t)comp[i];
		int32_t s1 = b >> 4;
		int32_t s2 = (int32_t)(int8_t)(b << 4) >> 4;
		if (invalid) {
			s1 >>= 3;
			s2 >>= 3;
		}
		int32_t nibs[2] = { s1, s2 };
		for (int n = 0; n < 2; n++) {
			int32_t out = (nibs[n] << shift) >> 1;
			switch (filter) {
			case 0x00:
				break;
			case 0x04:
				out += (prev0 >> 1) + ((-prev0) >> 5);
				break;
			case 0x08:
				out += prev0 + ((-(prev0 + (prev0 >> 1))) >> 5)
				       - (prev1 >> 1) + (prev1 >> 5);
				break;
			default:
				out += prev0 + ((-(prev0 + (prev0 << 2) + (prev0 << 3))) >> 7)
				       - (prev1 >> 1) + ((prev1 + (prev1 >> 1)) >> 4);
				break;
			}
			out = clip16(out);
			int16_t smp = (int16_t)(out << 1);
			*raw++ = smp;
			prev1 = (int16_t)prev0;
			prev0 = smp;
		}
	}
	previous[0] = prev0;
	previous[1] = prev1;
}

static inline int16_t gauss_eval(uint32_t frac, int16_t g0, int16_t g1, int16_t g2, int16_t g3)
{
	uint32_t idx = (frac >> 8) & 0xFFU;
	const int16_t *gt = &gauss[idx << 2];
	int32_t s = ((int32_t)gt[0] * (int32_t)g0
	           + (int32_t)gt[1] * (int32_t)g1
	           + (int32_t)gt[2] * (int32_t)g2
	           + (int32_t)gt[3] * (int32_t)g3) >> 11;
	return (int16_t)clip16(s);
}

static void mix_voices(struct aux_snes_hybrid_sram *sram, struct aux_snes_dsp_slot *slot)
{
	uint32_t n_pairs = slot->n_pairs;
	uint32_t stereo  = (slot->flags & AUX_SNES_FLAG_STEREO) ? 1U : 0U;
	uint32_t interp  = (slot->flags & AUX_SNES_FLAG_INTERP) ? 1U : 0U;
	uint32_t do_echo = (slot->flags & AUX_SNES_FLAG_ECHO) ? 1U : 0U;
	uint32_t sample_count = stereo ? (n_pairs << 1) : n_pairs;

	zero_words(MixBuffer, sample_count);
	if (do_echo)
		zero_words(EchoBuffer, sample_count);

	int32_t noise_gen = sram->noise_gen;
	uint32_t active = slot->ch_active_mask & 0xFFU;

	for (uint32_t ch_idx = 0; active != 0; ch_idx++, active >>= 1) {
		if (!(active & 1U))
			continue;

		struct aux_snes_ch *c = &slot->ch[ch_idx];
		struct aux_snes_ch_persist *pst = &sram->ch_state[ch_idx];

		uint32_t play_pairs = c->play_pairs;
		if (play_pairs == 0)
			continue;
		if (play_pairs > n_pairs)
			play_pairs = n_pairs;

		uint32_t freq0 = c->freq0;
		uint32_t count = c->count;
		uint32_t sample_ptr = c->sample_pointer;
		uint32_t env_error = c->env_error;
		uint32_t erate = c->erate;
		int32_t  envxx = c->envxx;
		int32_t  envx  = c->envx;
		int32_t  envx_target = c->envx_target;
		int32_t  sustain_level = c->sustain_level;
		int32_t  vol_l = c->volume_left;
		int32_t  vol_r = c->volume_right;
		int32_t  lvl_l = c->left_vol_level;
		int32_t  lvl_r = c->right_vol_level;
		uint8_t  state = c->state;
		uint8_t  is_noise = (uint8_t)(c->flags & AUX_SNES_CH_NOISE);
		uint8_t  ch_echo  = (uint8_t)((c->flags & AUX_SNES_CH_ECHO) && do_echo);
		uint8_t  last_blk = (uint8_t)((c->flags & AUX_SNES_CH_LAST_BLOCK) ? 1U : 0U);
		uint8_t  loop_flg = (uint8_t)((c->flags & AUX_SNES_CH_LOOP) ? 1U : 0U);

		uint32_t blk_cur = c->blk_off;
		uint32_t blk_end = (uint32_t)c->blk_off + (uint32_t)c->blk_cnt;

		if (c->flags & AUX_SNES_CH_RESET_HIST) {
			pst->previous[0] = 0;
			pst->previous[1] = 0;
			pst->gauss_hist[0] = 0;
			pst->gauss_hist[1] = 0;
			pst->gauss_hist[2] = 0;
			pst->gauss_hist[3] = 0;
		}

		int16_t g0 = pst->gauss_hist[0];
		int16_t g1 = pst->gauss_hist[1];
		int16_t g2 = pst->gauss_hist[2];
		int16_t g3 = pst->gauss_hist[3];
		int16_t cur_smp = pst->sample;
		int16_t nxt_smp = pst->next_sample;

		if (c->flags & AUX_SNES_CH_SYNC_HOST) {
			cur_smp = c->sample;
			nxt_smp = c->next_sample;
			g0 = cur_smp;
			g1 = cur_smp;
			g2 = cur_smp;
			g3 = nxt_smp;
		}

		if (c->flags & AUX_SNES_CH_NEEDS_DECODE) {
			if (blk_cur < blk_end) {
				decode_brr_block(slot->brr_blocks[blk_cur++], pst->decoded,
				                 pst->previous, &last_blk, &loop_flg);
			}
			cur_smp = pst->decoded[0];
			uint32_t sp = freq0 >> FIXED_POINT_SHIFT;
			if (sp == 0) sp = 1;
			if (sp >= SOUND_DECODE_LENGTH) sp = SOUND_DECODE_LENGTH - 1;
			sample_ptr = sp;
			nxt_smp = pst->decoded[sp];

			g0 = 0;
			g1 = 0;
			g2 = cur_smp;
			g3 = nxt_smp;
		}

		int16_t out_smp = (is_noise || !interp) ? cur_smp : gauss_eval(count, g0, g1, g2, g3);
		int32_t VL = ((int32_t)out_smp * lvl_l) >> 7;
		int32_t VR = stereo ? (((int32_t)out_smp * lvl_r) >> 7) : 0;

		for (uint32_t i = 0; i < play_pairs; i++) {
			int vol_changed = 0;
			env_error += erate;
			if (env_error >= FIXED_POINT) {
				uint32_t step = env_error >> FIXED_POINT_SHIFT;
				switch (state) {
				case SOUND_ATTACK:
					env_error &= FIXED_POINT_REMAINDER;
					envx += (int32_t)(step << 1);
					envxx = envx << ENVX_SHIFT;
					if (envx >= 126) {
						envx = 127;
						envxx = 127 << ENVX_SHIFT;
						if (sustain_level != 8) {
							state = SOUND_DECAY;
							erate = c->erate_decay;
							envx_target = (MAX_ENVELOPE_HEIGHT * sustain_level) >> 3;
						} else {
							state = SOUND_SUSTAIN;
							erate = c->erate_sustain;
							envx_target = 0;
						}
					}
					break;

				case SOUND_DECAY:
					while (env_error >= FIXED_POINT) {
						envxx = (envxx >> 8) * 255;
						env_error -= FIXED_POINT;
					}
					envx = envxx >> ENVX_SHIFT;
					if (envx <= envx_target) {
						if (envx <= 0)
							goto voice_done;
						state = SOUND_SUSTAIN;
						erate = c->erate_sustain;
						envx_target = 0;
					}
					break;

				case SOUND_SUSTAIN:
					while (env_error >= FIXED_POINT) {
						envxx = (envxx >> 8) * 255;
						env_error -= FIXED_POINT;
					}
					envx = envxx >> ENVX_SHIFT;
					if (envx <= 0)
						goto voice_done;
					break;

				case SOUND_RELEASE:
					while (env_error >= FIXED_POINT) {
						envxx -= (MAX_ENVELOPE_HEIGHT << ENVX_SHIFT) / 256;
						env_error -= FIXED_POINT;
					}
					envx = envxx >> ENVX_SHIFT;
					if (envx <= 0)
						goto voice_done;
					break;

				case SOUND_INCREASE_LINEAR:
					env_error &= FIXED_POINT_REMAINDER;
					envx += (int32_t)(step << 1);
					envxx = envx << ENVX_SHIFT;
					if (envx >= 126) {
						envx = 127;
						envxx = 127 << ENVX_SHIFT;
						state = SOUND_GAIN;
						erate = 0;
					}
					break;

				case SOUND_INCREASE_BENT_LINE:
					if (envx >= (MAX_ENVELOPE_HEIGHT * 3) / 4) {
						while (env_error >= FIXED_POINT) {
							envxx += (MAX_ENVELOPE_HEIGHT << ENVX_SHIFT) / 256;
							env_error -= FIXED_POINT;
						}
						envx = envxx >> ENVX_SHIFT;
					} else {
						env_error &= FIXED_POINT_REMAINDER;
						envx += (int32_t)(step << 1);
						envxx = envx << ENVX_SHIFT;
					}
					if (envx >= 126) {
						envx = 127;
						envxx = 127 << ENVX_SHIFT;
						state = SOUND_GAIN;
						erate = 0;
					}
					break;

				case SOUND_DECREASE_LINEAR:
					env_error &= FIXED_POINT_REMAINDER;
					envx -= (int32_t)(step << 1);
					envxx = envx << ENVX_SHIFT;
					if (envx <= 0)
						goto voice_done;
					break;

				case SOUND_DECREASE_EXPONENTIAL:
					while (env_error >= FIXED_POINT) {
						envxx = (envxx >> 8) * 255;
						env_error -= FIXED_POINT;
					}
					envx = envxx >> ENVX_SHIFT;
					if (envx <= 0)
						goto voice_done;
					break;

				case SOUND_GAIN:
				default:
					erate = 0;
					break;
				}
				lvl_l = (envx * vol_l) >> 7;
				lvl_r = (envx * vol_r) >> 7;
				vol_changed = 1;
			}

			count += freq0;
			if (count >= FIXED_POINT) {
				uint32_t adv = count >> FIXED_POINT_SHIFT;
				count &= FIXED_POINT_REMAINDER;

				if (!is_noise) {
					if (sample_ptr >= LAST_SAMPLE)
						goto voice_done;
					for (uint32_t k = 0; k < adv; k++) {
						g0 = g1;
						g1 = g2;
						g2 = g3;
						cur_smp = nxt_smp;
						sample_ptr++;
						if (sample_ptr >= SOUND_DECODE_LENGTH) {
							sample_ptr -= SOUND_DECODE_LENGTH;
							if (last_blk) {
								if (!loop_flg) {
									sample_ptr = LAST_SAMPLE;
									nxt_smp = cur_smp;
									g3 = nxt_smp;
									break;
								}
								last_blk = 0;
							}
							if (blk_cur < blk_end) {
								decode_brr_block(slot->brr_blocks[blk_cur++], pst->decoded,
								                 pst->previous, &last_blk, &loop_flg);
							}
						}
						nxt_smp = pst->decoded[sample_ptr];
						g3 = nxt_smp;
					}
					out_smp = interp ? gauss_eval(count, g0, g1, g2, g3) : cur_smp;
				} else {
					int32_t feedback = (noise_gen << 13) ^ (noise_gen << 14);
					noise_gen = (feedback & 0x4000) ^ (noise_gen >> 1);
					cur_smp = (int16_t)((noise_gen << 17) >> 17);
					out_smp = cur_smp;
				}

				VL = ((int32_t)out_smp * lvl_l) >> 7;
				if (stereo)
					VR = ((int32_t)out_smp * lvl_r) >> 7;
			} else if (interp && !is_noise) {
				out_smp = gauss_eval(count, g0, g1, g2, g3);
				VL = ((int32_t)out_smp * lvl_l) >> 7;
				if (stereo)
					VR = ((int32_t)out_smp * lvl_r) >> 7;
			} else if (vol_changed) {
				VL = ((int32_t)out_smp * lvl_l) >> 7;
				if (stereo)
					VR = ((int32_t)out_smp * lvl_r) >> 7;
			}

			if (stereo) {
				uint32_t idx = i << 1;
				MixBuffer[idx]     += VL;
				MixBuffer[idx + 1] += VR;
				if (ch_echo) {
					EchoBuffer[idx]     += VL;
					EchoBuffer[idx + 1] += VR;
				}
			} else {
				MixBuffer[i] += VL;
				if (ch_echo)
					EchoBuffer[i] += VL;
			}
		}

	voice_done:
		pst->gauss_hist[0] = g0;
		pst->gauss_hist[1] = g1;
		pst->gauss_hist[2] = g2;
		pst->gauss_hist[3] = g3;
		pst->sample = cur_smp;
		pst->next_sample = nxt_smp;
	}

	sram->noise_gen = noise_gen;
}

static void mix_output_stage(struct aux_snes_hybrid_sram *sram, struct aux_snes_dsp_slot *slot)
{
	uint32_t n_pairs = slot->n_pairs;
	uint32_t stereo  = (slot->flags & AUX_SNES_FLAG_STEREO) ? 1U : 0U;
	uint32_t do_echo = (slot->flags & AUX_SNES_FLAG_ECHO) ? 1U : 0U;
	uint32_t do_fir  = (slot->flags & AUX_SNES_FLAG_FIR) ? 1U : 0U;
	int sample_count = (int)(stereo ? (n_pairs << 1) : n_pairs);

	int mvol0 = slot->mvol0;
	int mvol1 = stereo ? slot->mvol1 : slot->mvol0;
	int evol0 = slot->evol0;
	int evol1 = stereo ? slot->evol1 : slot->evol0;
	int echo_fb = slot->echo_fb;
	int16_t *out = slot->out_pcm;

	if (!do_echo) {
		int even = sample_count & ~1;
		if (even > 0)
			snes_mix_noecho_mxu((const int *)MixBuffer, (short *)out, even, mvol0, mvol1);
		if (sample_count & 1) {
			int32_t v = (MixBuffer[even] * mvol0) >> 7;
			out[even] = (int16_t)clip16(v);
		}
		return;
	}

	int params[5] = { echo_fb, mvol0, mvol1, evol0, evol1 };
	int *echo = (int *)slot->echo_io;

	if (!do_fir) {
		int even = sample_count & ~1;
		if (even > 0)
			snes_mix_echo_nofir_mxu((const int *)MixBuffer, (const int *)EchoBuffer,
			                        echo, (short *)out, even, params);
		if (sample_count & 1) {
			int32_t E = echo[even];
			echo[even] = ((E * echo_fb) >> 7) + EchoBuffer[even];
			int32_t v = (MixBuffer[even] * mvol0 + E * evol0) >> 7;
			out[even] = (int16_t)clip16(v);
		}
		return;
	}

	uint32_t z = sram->echo_z;
	int taps[8];
	for (int k = 0; k < 8; k++)
		taps[k] = slot->filter_taps[k];

	if (stereo) {
		for (int k = 0; k < 16; k++)
			FirWin[k] = sram->echo_loop[(z - 16U + (uint32_t)k) & 15U];

		int pos = 0;
		while (pos < sample_count) {
			int chunk = sample_count - pos;
			if (chunk > 128) chunk = 128;
			snes_mix_echo_fir_stereo_mxu((const int *)MixBuffer + pos,
			                             (const int *)EchoBuffer + pos,
			                             echo + pos, (short *)out + pos,
			                             chunk, (int *)FirWin + 16, taps, params);
			for (int k = 0; k < 16; k++)
				FirWin[k] = FirWin[chunk + k];
			pos += chunk;
			z += (uint32_t)chunk;
		}
		for (int k = 0; k < 16; k++)
			sram->echo_loop[(z - 16U + (uint32_t)k) & 15U] = FirWin[k];
	} else {
		for (int k = 0; k < 8; k++)
			FirWin[k] = sram->echo_loop[(z - 8U + (uint32_t)k) & 7U];

		int pos = 0;
		while (pos < sample_count) {
			int chunk = sample_count - pos;
			if (chunk > 128) chunk = 128;
			int even = chunk & ~1;
			if (even > 0) {
				snes_mix_echo_fir_mono_mxu((const int *)MixBuffer + pos,
				                           (const int *)EchoBuffer + pos,
				                           echo + pos, (short *)out + pos,
				                           even, (int *)FirWin + 8, taps, params);
				for (int k = 0; k < 8; k++)
					FirWin[k] = FirWin[even + k];
				pos += even;
				z += (uint32_t)even;
			} else {
				int32_t E = echo[pos];
				FirWin[8] = E;
				int32_t f = E * taps[0]
				          + FirWin[7] * taps[1] + FirWin[6] * taps[2] + FirWin[5] * taps[3]
				          + FirWin[4] * taps[4] + FirWin[3] * taps[5] + FirWin[2] * taps[6]
				          + FirWin[1] * taps[7];
				f >>= 7;
				for (int k = 0; k < 8; k++)
					FirWin[k] = FirWin[k + 1];
				echo[pos] = ((f * echo_fb) >> 7) + EchoBuffer[pos];
				int32_t v = (MixBuffer[pos] * mvol0 + f * evol0) >> 7;
				out[pos] = (int16_t)clip16(v);
				pos++;
				z++;
			}
		}
		for (int k = 0; k < 8; k++)
			sram->echo_loop[(z - 8U + (uint32_t)k) & 7U] = FirWin[k];
	}
	sram->echo_z = z;
}

static void process_dsp_slot(struct aux_snes_dsp_slot *slot)
{
	struct aux_snes_hybrid_sram *sram = (struct aux_snes_hybrid_sram *)AUX_SNES_SRAM_ADDR;
	if (slot->n_pairs > 0 && slot->n_pairs <= AUX_SNES_MAX_PAIRS) {
		mix_voices(sram, slot);
		mix_output_stage(sram, slot);
	}
}

void aux_poll_dsp(void)
{
	struct aux_snes_hybrid_sram *sram = (struct aux_snes_hybrid_sram *)AUX_SNES_SRAM_ADDR;
	struct aux_snes_tcsm0 *tcsm0 = (struct aux_snes_tcsm0 *)AUX_SNES_TCSM0_ADDR;
	uint32_t done = sram->done_seq;
	uint32_t target = sram->submit_seq;
	while (done != target) {
		uint32_t cmd = sram->slot_cmd[done & 3U];
		if (cmd == AUX_SNES_CMD_DSP0 || cmd == AUX_SNES_CMD_DSP1) {
			process_dsp_slot(&tcsm0->dsp[cmd - AUX_SNES_CMD_DSP0].s);
			sram->dsp_jobs++;
		}
		done++;
		sram->jobs_done++;
		sram->done_seq = done;
		target = sram->submit_seq;
	}
}

void aux_main(void)
{
	struct aux_snes_hybrid_sram *sram = (struct aux_snes_hybrid_sram *)AUX_SNES_SRAM_ADDR;
	struct aux_snes_tcsm0 *tcsm0 = (struct aux_snes_tcsm0 *)AUX_SNES_TCSM0_ADDR;

	sram->done_seq = 0;
	sram->ppu_done_seq = 0;
	sram->jobs_done = 0;
	sram->dsp_jobs = 0;
	sram->ppu_jobs = 0;
	for (uint32_t i = 0; i < 128U; i++)
		tcsm0->tcache_tags[i] = 0xFFFFFFFFU;
	sram->magic = AUX_SNES_HYB_MAGIC;

	for (;;) {
		if (sram->submit_seq != sram->done_seq)
			aux_poll_dsp();
		if (sram->ppu_submit_seq != sram->ppu_done_seq) {
			process_snes_ppu_job(sram);
			sram->ppu_jobs++;
			sram->jobs_done++;
			sram->ppu_done_seq++;
		}
	}
}
