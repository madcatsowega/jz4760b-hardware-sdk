#ifndef _LIBJZAUX_AUDIO_H_
#define _LIBJZAUX_AUDIO_H_

#include <stdint.h>
#include <stddef.h>
#include "aux_audio_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct jz_aux_audio jz_aux_audio_t;

/* Open & boot the system-wide 330 MHz JZ4760B AUX+MXU Audio Coprocessor.
 * Automatically insmods jz_aux.ko if needed. Returns NULL if unavailable. */
jz_aux_audio_t *jz_aux_audio_open(void);

/* Stop AUX and gate power/clocks back to 0 mW. */
void jz_aux_audio_close(jz_aux_audio_t *ctx);

/* Info / telemetry */
uint32_t jz_aux_audio_hclk_mhz(const jz_aux_audio_t *ctx);
uint32_t jz_aux_audio_jobs_done(const jz_aux_audio_t *ctx);

/* ---- 40-Voice 4-Operator FM MIDI Synth API (persistent in 16 KB TCSM0) ---- */
int  jz_aux_fm_alloc_voice(jz_aux_audio_t *ctx);
void jz_aux_fm_free_voice(jz_aux_audio_t *ctx, int idx);
volatile struct aux_fm_voice *jz_aux_fm_get_voice(jz_aux_audio_t *ctx, int idx);
int  jz_aux_fm_active_count(const jz_aux_audio_t *ctx);

/* Render all allocated active FM voices for n_frames (<= 1024) stereo frames.
 * Outputs saturated S16 stereo PCM into out_stereo (or int32 mix if out_mix32 != NULL).
 * Sets *out_fin_lo / *out_fin_hi bitmasks for voices that finished during this render.
 * Returns 1 on success, 0 on error/fallback. */
int  jz_aux_fm_render_s16(jz_aux_audio_t *ctx, int16_t *out_stereo, uint32_t n_frames,
                          uint32_t *out_fin_lo, uint32_t *out_fin_hi);
int  jz_aux_fm_render_mix32(jz_aux_audio_t *ctx, int32_t *out_lr, uint32_t n_frames,
                            uint32_t *out_fin_lo, uint32_t *out_fin_hi);

/* ---- System-Wide PCM Mixer & Resampler API (TCSM1 + MXU SIMD) ---- */
int  jz_aux_pcm_mix_s16(jz_aux_audio_t *ctx, const int16_t *src, uint32_t n_frames,
                        int mono, int clear_first, int saturate_now,
                        int32_t gain_l_q14, int32_t gain_r_q14,
                        int16_t *dst_stereo);

#ifdef __cplusplus
}
#endif

#endif /* _LIBJZAUX_AUDIO_H_ */
