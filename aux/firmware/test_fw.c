#include <stdint.h>

/* Shared mailbox at start of 16 KB TCSM0 (0x132B0000) */
struct aux_test_mbox {
	volatile uint32_t magic;       /* AUX writes 0x41555846 ("AUXF") once booted */
	volatile uint32_t cmd_seq;     /* Main CPU increments to submit a job */
	volatile uint32_t done_seq;    /* AUX sets == cmd_seq when job finishes */
	volatile uint32_t count;       /* Number of stereo samples to mix */
	volatile uint32_t cycles_est;  /* Heartbeat / job counter */
	volatile int32_t  gain_l;      /* Fixed-point 16.16 gain */
	volatile int32_t  gain_r;
	volatile uint32_t reserved;
	/* Input buffer (up to 1024 stereo samples = 4 KB) */
	volatile int16_t  in_pcm[2048];
	/* Output buffer (up to 1024 stereo samples = 4 KB) */
	volatile int16_t  out_pcm[2048];
};

static inline int16_t sat16(int32_t v)
{
	if (v > 32767) return 32767;
	if (v < -32768) return -32768;
	return (int16_t)v;
}

void aux_main(void)
{
	struct aux_test_mbox *mb = (struct aux_test_mbox *)0x132B0000U;
	uint32_t last_seq = 0;

	mb->done_seq = 0;
	mb->cycles_est = 0;
	mb->magic = 0x41555846U; /* "AUXF" = C firmware alive! */

	for (;;) {
		uint32_t seq = mb->cmd_seq;
		if (seq != last_seq) {
			uint32_t n = mb->count;
			int32_t gl = mb->gain_l;
			int32_t gr = mb->gain_r;
			if (n > 1024) n = 1024;
			for (uint32_t i = 0; i < n; i++) {
				int32_t l = ((int32_t)mb->in_pcm[i * 2] * gl) >> 15;
				int32_t r = ((int32_t)mb->in_pcm[i * 2 + 1] * gr) >> 15;
				mb->out_pcm[i * 2]     = sat16(l);
				mb->out_pcm[i * 2 + 1] = sat16(r);
			}
			mb->cycles_est++;
			last_seq = seq;
			mb->done_seq = seq;
		}
	}
}
