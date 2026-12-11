#include "libjzaux_audio.h"
#include "aux_audio_fw.h"
#include <libjzaux.h>

#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <unistd.h>
#include <sched.h>
#include <pthread.h>
#include <sys/resource.h>

#ifndef SCHED_IDLE
#define SCHED_IDLE 5
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define LOG10_32767     4.5154366811416989472479934140484
#define LOGTABLE_FACTOR (4096.0 / LOG10_32767)

struct jz_aux_audio {
	jz_aux_ctx_t *aux;
	volatile struct aux_audio_sram *sram;
	volatile struct aux_audio_bank *bank;
	volatile struct aux_audio_buf  *buf;
	uint32_t submit_seq;
	uint32_t alloc_mask_lo;
	uint32_t alloc_mask_hi;
	uint32_t jobs_done;
	int active;

	/*
	 * SCHED_IDLE anti-idle guard thread (JZ4760B silicon erratum workaround):
	 * Linux cpu_idle() -> MIPS `wait` (LCR_LPM_IDLE) corrupts a running AUX core.
	 * Instead of spinning inside the high-priority (nice -20) SDL audio thread
	 * (which would starve the main game thread!), the audio thread sleeps with
	 * usleep(1000) (~0% CPU) while this SCHED_IDLE thread stays runnable ONLY
	 * during active AUX jobs:
	 *   - When the game thread is rendering: SCHED_IDLE uses ~0% CPU.
	 *   - If the game thread sleeps mid-job: Linux runs SCHED_IDLE instead of
	 *     cpu_idle() `wait`, 100% preventing the AUX corruption erratum!
	 *   - Between AUX jobs: SCHED_IDLE blocks on guard_cv (0% CPU).
	 */
	pthread_t       guard_thr;
	pthread_mutex_t guard_mtx;
	pthread_cond_t  guard_cv;
	volatile int    guard_busy;
	volatile int    guard_stop;
	int             guard_started;
};

static void *aux_idle_guard_fn(void *arg)
{
	jz_aux_audio_t *ctx = (jz_aux_audio_t *)arg;
	struct sched_param sp;
	memset(&sp, 0, sizeof(sp));
	if (sched_setscheduler(0, SCHED_IDLE, &sp) < 0) {
		setpriority(PRIO_PROCESS, 0, 19);
	}

	for (;;) {
		pthread_mutex_lock(&ctx->guard_mtx);
		while (!ctx->guard_busy && !ctx->guard_stop)
			pthread_cond_wait(&ctx->guard_cv, &ctx->guard_mtx);
		int stop = ctx->guard_stop;
		pthread_mutex_unlock(&ctx->guard_mtx);
		if (stop)
			break;
		while (ctx->guard_busy && !ctx->guard_stop) {
			__asm__ __volatile__("" ::: "memory");
		}
	}
	return NULL;
}

static inline void guard_arm(jz_aux_audio_t *ctx)
{
	if (!ctx->guard_started)
		return;
	pthread_mutex_lock(&ctx->guard_mtx);
	ctx->guard_busy = 1;
	pthread_cond_signal(&ctx->guard_cv);
	pthread_mutex_unlock(&ctx->guard_mtx);
}

static inline void guard_disarm(jz_aux_audio_t *ctx)
{
	if (!ctx->guard_started)
		return;
	ctx->guard_busy = 0;
	__sync_synchronize();
}

static int aux_wait_done(jz_aux_audio_t *ctx, uint32_t want_seq, int yield_hint)
{
	/* Fast-path spin (~2 us) in case the job already completed. */
	for (int i = 0; i < 64; i++) {
		if (ctx->sram->done_seq >= want_seq)
			return 1;
	}

	if (yield_hint && ctx->guard_started) {
		/* Sleep in 1-jiffy (4 ms @ HZ=250) steps at ~0% CPU while the
		 * SCHED_IDLE guard thread blocks Linux cpu_idle() MIPS `wait`. */
		for (int sleeps = 0; sleeps < 500; sleeps++) {
			if (ctx->sram->done_seq >= want_seq)
				return 1;
			usleep(1000);
		}
	} else {
		/* Short job (< ~1.5 ms): spin briefly without sleeping. */
		int spins = 0;
		while (ctx->sram->done_seq < want_seq) {
			if (++spins > 5000000)
				break;
		}
		if (ctx->sram->done_seq >= want_seq)
			return 1;
	}

	fprintf(stderr, "[jz_aux_audio] WARNING: AUX timeout (done=%u want=%u), disabling AUX!\n",
	        ctx->sram->done_seq, want_seq);
	ctx->active = 0;
	return 0;
}

static void init_sram_tables(volatile struct aux_audio_sram *sram)
{
	/* 1. Exact quarter-wave of 4096-entry sine table (0..1024 inclusive) */
	for (int i = 0; i <= 1024; i++) {
		sram->sine_q[i] = (int16_t)(32767.0 * sin((double)i * 2.0 * M_PI / 4096.0));
	}
	sram->sine_q[1025] = 32767;

	/* 2. Exact 4096-entry log table */
	for (int i = 0; i < 4096; i++) {
		sram->log_tbl[i] = (uint16_t)pow(10.0, (double)i / LOGTABLE_FACTOR);
	}

	/* 3. Exact 257-entry vibrato table covering [-8192..+8192] in steps of 64 */
	for (int i = 0; i <= 256; i++) {
		double x = ((double)(i * 64) / 16384.0 - 0.5) * 256.0 / 12.0;
		sram->vib_tbl[i] = (int32_t)((pow(2.0, x) - 1.0) * 65536.0);
	}
}

jz_aux_audio_t *jz_aux_audio_open(void)
{
	jz_aux_ctx_t *aux = jz_aux_open();
	if (!aux)
		return NULL;

	if (!aux->sram || aux->sram_mapped_size < sizeof(struct aux_audio_sram)) {
		jz_aux_close(aux);
		return NULL;
	}
	volatile uint8_t *tcsm1 = (volatile uint8_t *)jz_aux_map_tcsm1(aux);
	if (!tcsm1) {
		jz_aux_close(aux);
		return NULL;
	}

	volatile struct aux_audio_sram *sram = (volatile struct aux_audio_sram *)aux->sram;
	volatile uint32_t *s32 = (volatile uint32_t *)aux->sram;
	for (size_t i = 0; i < 16; i++)
		s32[i] = 0;

	/* Populate exact sine/log/vibrato tables into zero-wait-state SRAM Bank 0 */
	init_sram_tables(sram);

	if (jz_aux_load(aux, aux_audio_fw, sizeof(aux_audio_fw), 1, 1) < 0) {
		jz_aux_close(aux);
		return NULL;
	}

	int tries = 200000;
	while (sram->magic != AUX_AUD_MAGIC && --tries > 0)
		;
	if (sram->magic != AUX_AUD_MAGIC) {
		jz_aux_close(aux);
		return NULL;
	}

	jz_aux_audio_t *ctx = (jz_aux_audio_t *)calloc(1, sizeof(*ctx));
	if (!ctx) {
		jz_aux_close(aux);
		return NULL;
	}
	ctx->aux    = aux;
	ctx->sram   = sram;
	ctx->bank   = (volatile struct aux_audio_bank *)aux->tcsm0;
	ctx->buf    = (volatile struct aux_audio_buf  *)(tcsm1 + AUX_AUD_BUF_OFFSET);
	ctx->active = 1;

	pthread_mutex_init(&ctx->guard_mtx, NULL);
	pthread_cond_init(&ctx->guard_cv, NULL);
	ctx->guard_busy = 0;
	ctx->guard_stop = 0;
	if (pthread_create(&ctx->guard_thr, NULL, aux_idle_guard_fn, ctx) == 0) {
		ctx->guard_started = 1;
	} else {
		ctx->guard_started = 0;
	}

	FILE *lf = fopen("/tmp/aux_audio.log", "w");
	if (lf) {
		fprintf(lf, "ACTIVE hclk=%uMHz cclk=%uMHz fw=%uB guard=%d\n",
		        aux->info.hclk_mhz, aux->info.cclk_mhz, (unsigned)sizeof(aux_audio_fw),
		        ctx->guard_started);
		fclose(lf);
	}
	return ctx;
}

void jz_aux_audio_close(jz_aux_audio_t *ctx)
{
	if (!ctx)
		return;
	if (ctx->guard_started) {
		pthread_mutex_lock(&ctx->guard_mtx);
		ctx->guard_stop = 1;
		ctx->guard_busy = 0;
		pthread_cond_signal(&ctx->guard_cv);
		pthread_mutex_unlock(&ctx->guard_mtx);
		pthread_join(ctx->guard_thr, NULL);
		ctx->guard_started = 0;
	}
	pthread_cond_destroy(&ctx->guard_cv);
	pthread_mutex_destroy(&ctx->guard_mtx);

	FILE *lf = fopen("/tmp/aux_audio.log", "a");
	if (lf) {
		fprintf(lf, "SHUTDOWN jobs=%u\n", ctx->jobs_done);
		fclose(lf);
	}
	if (ctx->aux)
		jz_aux_close(ctx->aux);
	free(ctx);
}

uint32_t jz_aux_audio_hclk_mhz(const jz_aux_audio_t *ctx)
{
	return (ctx && ctx->aux) ? ctx->aux->info.hclk_mhz : 0;
}

uint32_t jz_aux_audio_jobs_done(const jz_aux_audio_t *ctx)
{
	return ctx ? ctx->jobs_done : 0;
}

int jz_aux_fm_alloc_voice(jz_aux_audio_t *ctx)
{
	if (!ctx || !ctx->active)
		return -1;
	uint32_t free_lo = ~ctx->alloc_mask_lo;
	if (free_lo) {
		int idx = __builtin_ctz(free_lo);
		ctx->alloc_mask_lo |= (1U << idx);
		return idx;
	}
	uint32_t free_hi = (~ctx->alloc_mask_hi) & 0xFFU;
	if (free_hi) {
		int idx = __builtin_ctz(free_hi);
		ctx->alloc_mask_hi |= (1U << idx);
		return 32 + idx;
	}
	return -1;
}

void jz_aux_fm_free_voice(jz_aux_audio_t *ctx, int idx)
{
	if (!ctx || idx < 0 || idx >= AUX_FM_MAX_VOICES)
		return;
	if (idx < 32)
		ctx->alloc_mask_lo &= ~(1U << idx);
	else
		ctx->alloc_mask_hi &= ~(1U << (idx - 32));
	ctx->bank->voices[idx].active = 0;
}

volatile struct aux_fm_voice *jz_aux_fm_get_voice(jz_aux_audio_t *ctx, int idx)
{
	if (!ctx || idx < 0 || idx >= AUX_FM_MAX_VOICES)
		return NULL;
	return &ctx->bank->voices[idx];
}

int jz_aux_fm_active_count(const jz_aux_audio_t *ctx)
{
	if (!ctx) return 0;
	return __builtin_popcount(ctx->alloc_mask_lo) + __builtin_popcount(ctx->alloc_mask_hi & 0xFFU);
}

static int fm_render_internal(jz_aux_audio_t *ctx, uint32_t n_frames, int do_saturate,
                              uint32_t *out_fin_lo, uint32_t *out_fin_hi)
{
	if (!ctx || !ctx->active || n_frames == 0 || n_frames > AUX_AUD_MAX_FRAMES)
		return 0;

	volatile struct aux_audio_bank *bank = ctx->bank;
	bank->op               = AUX_AUD_OP_FMMIDI;
	bank->n_frames         = n_frames;
	bank->flags            = AUX_AUD_FLAG_CLEAR_MIX | (do_saturate ? AUX_AUD_FLAG_SATURATE : 0U);
	bank->voice_mask_lo    = ctx->alloc_mask_lo;
	bank->voice_mask_hi    = ctx->alloc_mask_hi & 0xFFU;
	bank->finished_mask_lo = 0;
	bank->finished_mask_hi = 0;

	int n_voices = jz_aux_fm_active_count(ctx);
	int yield_hint = (n_frames * (uint32_t)n_voices >= 2048U) ? 1 : 0;

	if (yield_hint)
		guard_arm(ctx);

	__sync_synchronize();
	uint32_t want = ++ctx->submit_seq;
	ctx->sram->submit_seq = want;

	int ok = aux_wait_done(ctx, want, yield_hint);

	if (yield_hint)
		guard_disarm(ctx);

	if (!ok)
		return 0;

	if (out_fin_lo) *out_fin_lo = bank->finished_mask_lo;
	if (out_fin_hi) *out_fin_hi = bank->finished_mask_hi;
	ctx->jobs_done++;
	return 1;
}

int jz_aux_fm_render_s16(jz_aux_audio_t *ctx, int16_t *out_stereo, uint32_t n_frames,
                         uint32_t *out_fin_lo, uint32_t *out_fin_hi)
{
	if (!fm_render_internal(ctx, n_frames, 1, out_fin_lo, out_fin_hi))
		return 0;

	const volatile uint32_t *src32 = (const volatile uint32_t *)ctx->buf->out_pcm;
	if (((uintptr_t)out_stereo & 3U) == 0) {
		uint32_t *dst32 = (uint32_t *)out_stereo;
		for (uint32_t i = 0; i < n_frames; i++)
			dst32[i] = src32[i];
	} else {
		const volatile int16_t *src16 = ctx->buf->out_pcm;
		uint32_t n2 = n_frames << 1;
		for (uint32_t i = 0; i < n2; i++)
			out_stereo[i] = src16[i];
	}
	return 1;
}

int jz_aux_fm_render_mix32(jz_aux_audio_t *ctx, int32_t *out_lr, uint32_t n_frames,
                           uint32_t *out_fin_lo, uint32_t *out_fin_hi)
{
	if (!fm_render_internal(ctx, n_frames, 0, out_fin_lo, out_fin_hi))
		return 0;

	const volatile int32_t *src = ctx->buf->mix_lr;
	uint32_t n2 = n_frames << 1;
	for (uint32_t i = 0; i < n2; i++)
		out_lr[i] += src[i];
	return 1;
}

int jz_aux_pcm_mix_s16(jz_aux_audio_t *ctx, const int16_t *src, uint32_t n_frames,
                       int mono, int clear_first, int saturate_now,
                       int32_t gain_l_q14, int32_t gain_r_q14,
                       int16_t *dst_stereo)
{
	if (!ctx || !ctx->active || n_frames == 0 || n_frames > AUX_AUD_MAX_FRAMES)
		return 0;

	uint32_t in_samples = mono ? n_frames : (n_frames << 1);
	volatile uint32_t *dst_in = (volatile uint32_t *)ctx->buf->in_pcm;
	if (((uintptr_t)src & 3U) == 0) {
		const uint32_t *s32 = (const uint32_t *)src;
		uint32_t nw = (in_samples + 1U) >> 1;
		for (uint32_t i = 0; i < nw; i++)
			dst_in[i] = s32[i];
	} else {
		volatile int16_t *d16 = ctx->buf->in_pcm;
		for (uint32_t i = 0; i < in_samples; i++)
			d16[i] = src[i];
	}

	volatile struct aux_audio_bank *bank = ctx->bank;
	bank->op       = AUX_AUD_OP_MIX_S16;
	bank->n_frames = n_frames;
	bank->flags    = (clear_first ? AUX_AUD_FLAG_CLEAR_MIX : 0U)
	               | (saturate_now ? AUX_AUD_FLAG_SATURATE : 0U)
	               | (mono ? AUX_AUD_FLAG_MONO_IN : 0U);
	bank->gain_l   = gain_l_q14;
	bank->gain_r   = gain_r_q14;

	__sync_synchronize();
	uint32_t want = ++ctx->submit_seq;
	ctx->sram->submit_seq = want;

	if (!aux_wait_done(ctx, want, 0))
		return 0;

	if (saturate_now && dst_stereo) {
		const volatile uint32_t *src32 = (const volatile uint32_t *)ctx->buf->out_pcm;
		uint32_t *d32 = (uint32_t *)dst_stereo;
		for (uint32_t i = 0; i < n_frames; i++)
			d32[i] = src32[i];
	}
	ctx->jobs_done++;
	return 1;
}
