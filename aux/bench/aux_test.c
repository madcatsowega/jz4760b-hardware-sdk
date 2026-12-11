#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "libjzaux.h"

struct aux_test_mbox {
	volatile uint32_t magic;
	volatile uint32_t cmd_seq;
	volatile uint32_t done_seq;
	volatile uint32_t count;
	volatile uint32_t cycles_est;
	volatile int32_t  gain_l;
	volatile int32_t  gain_r;
	volatile uint32_t reserved;
	volatile int16_t  in_pcm[2048];
	volatile int16_t  out_pcm[2048];
};

static double now_ms(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec * 1000.0 + ts.tv_nsec / 1e6;
}

int main(int argc, char **argv)
{
	const char *fw_path = (argc > 1) ? argv[1] : "/tmp/test_fw.bin";

	jz_aux_ctx_t *aux = jz_aux_open();
	if (!aux) {
		perror("jz_aux_open");
		return 1;
	}
	printf("[aux_test] Opened /dev/jz_aux: CCLK=%u MHz HCLK=%u MHz TCSM0=%uKB TCSM1=%uKB SRAM=%uKB (bmp=0x%02x)\n",
	       aux->info.cclk_mhz, aux->info.hclk_mhz,
	       aux->info.tcsm0_size >> 10, aux->info.tcsm1_size >> 10,
	       aux->info.sram_size >> 10, aux->info.sram_bitmap);

	if (jz_aux_load_file(aux, fw_path, 1, 1) < 0) {
		perror("jz_aux_load_file");
		jz_aux_close(aux);
		return 1;
	}

	volatile struct aux_test_mbox *mb = (volatile struct aux_test_mbox *)aux->tcsm0;
	int tries = 100000;
	while (mb->magic != 0x41555846U && --tries > 0)
		;
	printf("[aux_test] Firmware boot: magic=0x%08x (tries_left=%d)\n", mb->magic, tries);
	if (mb->magic != 0x41555846U) {
		jz_aux_close(aux);
		return 1;
	}

	/* Fill 735 stereo samples (1 PS1 audio frame @ 44.1 kHz) */
	for (int i = 0; i < 735; i++) {
		mb->in_pcm[i * 2]     = (int16_t)(i * 20 - 7000);
		mb->in_pcm[i * 2 + 1] = (int16_t)(7000 - i * 15);
	}
	mb->count  = 735;
	mb->gain_l = 16384; /* 0.5x */
	mb->gain_r = 49152; /* 1.5x */

	/* Benchmark 200 frames of AUX processing */
	double t0 = now_ms();
	uint32_t seq = 0;
	for (int iter = 0; iter < 200; iter++) {
		mb->cmd_seq = ++seq;
		while (mb->done_seq != seq)
			;
	}
	double dt = now_ms() - t0;

	/* Verify exact math on sample 100 */
	int16_t exp_l = (int16_t)(((int32_t)(100 * 20 - 7000) * 16384) >> 15);
	int16_t exp_r = (int16_t)(((int32_t)(7000 - 100 * 15) * 49152) >> 15);
	printf("[aux_test] 200 x 735-sample frames in %.2f ms (%.3f ms/frame)! jobs=%u sample[100]=(%d,%d) exp=(%d,%d) %s\n",
	       dt, dt / 200.0, mb->cycles_est,
	       mb->out_pcm[200], mb->out_pcm[201], exp_l, exp_r,
	       (mb->out_pcm[200] == exp_l && mb->out_pcm[201] == exp_r) ? "PASS!" : "MISMATCH!");

	jz_aux_close(aux);
	return 0;
}
