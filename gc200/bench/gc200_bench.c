#include "../lib/libgc200.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static double now_ms(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec * 1000.0 + ts.tv_nsec / 1e6;
}

static uint32_t read_px32(const gc200_surface_t *s, int x, int y)
{
	const uint8_t *row = (const uint8_t *)s->virt + y * s->stride;
	return ((const uint32_t *)row)[x];
}

static uint16_t read_px16(const gc200_surface_t *s, int x, int y)
{
	const uint8_t *row = (const uint8_t *)s->virt + y * s->stride;
	return ((const uint16_t *)row)[x];
}

int main(void)
{
	gc200_ctx_t *ctx = gc200_open();
	if (!ctx) {
		perror("gc200_open(/dev/gc200) failed");
		return 1;
	}

	struct gc200_info info;
	gc200_get_info(ctx, &info);
	printf("GC200 OPEN OK: model=0x%x rev=0x%04x clk=%uMHz feat=0x%08x mf0=0x%08x\n",
	       info.model, info.revision, info.clock_mhz, info.features, info.minor_features0);

	gc200_surface_t fb32, fb16, spr;
	if (gc200_alloc_surface(ctx, 640, 480, GC200_FMT_ABGR8888, 0, &fb32) < 0 ||
	    gc200_alloc_surface(ctx, 640, 480, GC200_FMT_RGB565,   0, &fb16) < 0 ||
	    gc200_alloc_surface(ctx, 64,  64,  GC200_FMT_ABGR8888, 0, &spr)  < 0) {
		fprintf(stderr, "Surface alloc failed!\n");
		gc200_close(ctx);
		return 1;
	}
	printf("ALLOC OK: fb32=0x%08x (%uB) fb16=0x%08x (%uB) spr=0x%08x (%uB)\n",
	       fb32.phys_addr, fb32.alloc_size, fb16.phys_addr, fb16.alloc_size,
	       spr.phys_addr, spr.alloc_size);

	/* Fill sprite on CPU: RGBA bytes (R=200, G=40, B=20, A=128) -> LE uint32 = 0x801428C8 */
	for (int y = 0; y < 64; ++y) {
		uint32_t *row = (uint32_t *)((uint8_t *)spr.virt + y * spr.stride);
		for (int x = 0; x < 64; ++x)
			row[x] = 0x801428C8U; /* R=200, G=40, B=20, A=128 */
	}
	gc200_sync_surface(ctx, &spr, GC200_SYNC_TO_DEVICE);

	/* TEST 1: Solid fill ABGR8888 with pure blue ARGB=0xFF0000FF (R=0,G=0,B=255,A=255) */
	gc200_begin(ctx);
	gc200_set_dest(ctx, &fb32);
	gc200_fill_rect(ctx, 0, 0, 640, 480, 0xFF0000FFU, GC200_BLEND_NONE);
	int rc = gc200_flush(ctx);
	gc200_sync_surface(ctx, &fb32, GC200_SYNC_FROM_DEVICE);
	uint32_t p_fill = read_px32(&fb32, 100, 100);
	printf("TEST 1 (Fill ABGR8888 blue 0xFF0000FF -> LE 0xFFFF0000): rc=%d got=0x%08x (R=%u G=%u B=%u A=%u)\n",
	       rc, p_fill, p_fill & 0xFF, (p_fill >> 8) & 0xFF, (p_fill >> 16) & 0xFF, (p_fill >> 24) & 0xFF);

	/* TEST 2: Alpha blend sprite (R=200,G=40,B=20,A=128) over blue (R=0,G=0,B=255) */
	/* Expected: R~100, G~20, B~137 */
	gc200_begin(ctx);
	gc200_set_dest(ctx, &fb32);
	gc200_blit(ctx, &spr, 0, 0, 100, 100, 64, 64, GC200_BLEND_ALPHA, 255, 0x00FFFFFFU);
	rc = gc200_flush(ctx);
	gc200_sync_surface(ctx, &fb32, GC200_SYNC_FROM_DEVICE);
	uint32_t p_blend = read_px32(&fb32, 110, 110);
	printf("TEST 2 (Alpha Blend expected R~100 G~20 B~137): rc=%d got=0x%08x (R=%u G=%u B=%u A=%u)\n",
	       rc, p_blend, p_blend & 0xFF, (p_blend >> 8) & 0xFF, (p_blend >> 16) & 0xFF, (p_blend >> 24) & 0xFF);

	/* TEST 3: Global opacity=128 (effective alpha ~64 -> R~50, G~10, B~196) */
	gc200_begin(ctx);
	gc200_set_dest(ctx, &fb32);
	gc200_blit(ctx, &spr, 0, 0, 200, 100, 64, 64, GC200_BLEND_ALPHA, 128, 0x00FFFFFFU);
	rc = gc200_flush(ctx);
	gc200_sync_surface(ctx, &fb32, GC200_SYNC_FROM_DEVICE);
	uint32_t p_op = read_px32(&fb32, 210, 110);
	printf("TEST 3 (Opacity=128 expected R~50 G~10 B~196): rc=%d got=0x%08x (R=%u G=%u B=%u A=%u)\n",
	       rc, p_op, p_op & 0xFF, (p_op >> 8) & 0xFF, (p_op >> 16) & 0xFF, (p_op >> 24) & 0xFF);

	/* TEST 4: Cross-format ABGR8888 -> RGB565 hardware present */
	/* Blue pixel at (10,10): RGB565 = 0x001F; Blended pixel at (110,110): R~100(12), G~20(5), B~137(17) -> ~0x60B1 */
	gc200_begin(ctx);
	gc200_set_dest(ctx, &fb16);
	gc200_blit(ctx, &fb32, 0, 0, 0, 0, 640, 480, GC200_BLEND_NONE, 255, 0x00FFFFFFU);
	rc = gc200_flush(ctx);
	gc200_sync_surface(ctx, &fb16, GC200_SYNC_FROM_DEVICE);
	uint16_t p16_blue  = read_px16(&fb16, 10, 10);
	uint16_t p16_blend = read_px16(&fb16, 110, 110);
	printf("TEST 4 (ABGR8888->RGB565): rc=%d blue=0x%04x (exp 0x001f) blend=0x%04x\n",
	       rc, p16_blue, p16_blend);

	/* TEST 5: Stretch blit 64x64 -> 128x128 */
	gc200_begin(ctx);
	gc200_set_dest(ctx, &fb32);
	gc200_stretch_blit(ctx, &spr, 0, 0, 64, 64, 300, 200, 128, 128, GC200_BLEND_ALPHA, 255, 0x00FFFFFFU);
	rc = gc200_flush(ctx);
	gc200_sync_surface(ctx, &fb32, GC200_SYNC_FROM_DEVICE);
	uint32_t p_str = read_px32(&fb32, 420, 320);
	printf("TEST 5 (Stretch 64->128 at edge 420,320): rc=%d got=0x%08x (R=%u G=%u B=%u)\n",
	       rc, p_str, p_str & 0xFF, (p_str >> 8) & 0xFF, (p_str >> 16) & 0xFF);

	/* BENCHMARK: 60 frames of [640x480 clear + 60 alpha-blended 64x64 sprites + ABGR8888->RGB565] */
	const int NFRAMES = 60;
	double t0 = now_ms();
	for (int f = 0; f < NFRAMES; ++f) {
		gc200_begin(ctx);
		gc200_set_dest(ctx, &fb32);
		gc200_fill_rect(ctx, 0, 0, 640, 480, 0xFF102040U, GC200_BLEND_NONE);
		for (int i = 0; i < 60; ++i) {
			int dx = ((i * 53 + f * 3) % 576);
			int dy = ((i * 37 + f * 2) % 416);
			gc200_blit(ctx, &spr, 0, 0, dx, dy, 64, 64, GC200_BLEND_ALPHA, 255, 0x00FFFFFFU);
		}
		gc200_set_dest(ctx, &fb16);
		gc200_blit(ctx, &fb32, 0, 0, 0, 0, 640, 480, GC200_BLEND_NONE, 255, 0x00FFFFFFU);
		rc = gc200_flush(ctx);
		if (rc < 0) {
			fprintf(stderr, "Flush failed on frame %d!\n", f);
			break;
		}
	}
	double dt = now_ms() - t0;
	printf("GC200 BENCH 1 (640x480 32-bit + 60 alpha sprites + 32->16): %d frames in %.1f ms = %.1f FPS (%.2f ms/frame)\n",
	       NFRAMES, dt, NFRAMES * 1000.0 / dt, dt / NFRAMES);

	/* BENCHMARK 2: Direct-to-RGB565 (no intermediate 32-bit FB, zero copy!) */
	t0 = now_ms();
	for (int f = 0; f < NFRAMES; ++f) {
		gc200_begin(ctx);
		gc200_set_dest(ctx, &fb16);
		gc200_fill_rect(ctx, 0, 0, 640, 480, 0xFF102040U, GC200_BLEND_NONE);
		for (int i = 0; i < 60; ++i) {
			int dx = ((i * 53 + f * 3) % 576);
			int dy = ((i * 37 + f * 2) % 416);
			gc200_blit(ctx, &spr, 0, 0, dx, dy, 64, 64, GC200_BLEND_ALPHA, 255, 0x00FFFFFFU);
		}
		rc = gc200_flush(ctx);
		if (rc < 0) break;
	}
	dt = now_ms() - t0;
	printf("GC200 BENCH 2 (Direct-to-RGB565 640x480 + 60 32-bit alpha sprites): %d frames in %.1f ms = %.1f FPS (%.2f ms/frame)!\n",
	       NFRAMES, dt, NFRAMES * 1000.0 / dt, dt / NFRAMES);

	/* BENCHMARK 3: Direct-to-RGB565 320x240 + 60 alpha sprites */
	t0 = now_ms();
	for (int f = 0; f < NFRAMES; ++f) {
		gc200_begin(ctx);
		gc200_set_dest(ctx, &fb16);
		gc200_set_clip(ctx, 0, 0, 320, 240);
		gc200_fill_rect(ctx, 0, 0, 320, 240, 0xFF102040U, GC200_BLEND_NONE);
		for (int i = 0; i < 60; ++i) {
			int dx = ((i * 29 + f * 3) % 256);
			int dy = ((i * 19 + f * 2) % 176);
			gc200_blit(ctx, &spr, 0, 0, dx, dy, 64, 64, GC200_BLEND_ALPHA, 255, 0x00FFFFFFU);
		}
		rc = gc200_flush(ctx);
		if (rc < 0) break;
	}
	dt = now_ms() - t0;
	printf("GC200 BENCH 3 (Direct-to-RGB565 320x240 + 60 32-bit alpha sprites): %d frames in %.1f ms = %.1f FPS (%.2f ms/frame)!\n",
	       NFRAMES, dt, NFRAMES * 1000.0 / dt, dt / NFRAMES);

	gc200_free_surface(ctx, &spr);
	gc200_free_surface(ctx, &fb16);
	gc200_free_surface(ctx, &fb32);
	gc200_close(ctx);
	return 0;
}
