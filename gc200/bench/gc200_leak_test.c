#include "../lib/libgc200.h"
#include <stdio.h>
#include <stdint.h>
#include <string.h>

int main(void) {
    gc200_ctx_t *ctx = gc200_open();
    if (!ctx) { perror("gc200_open"); return 1; }

    int errs = 0;
    for (int i = 0; i < 200; ++i) {
        gc200_surface_t dst, src;
        if (gc200_alloc_surface(ctx, 640, 480, GC200_FMT_ABGR8888, 0, &dst) < 0 ||
            gc200_alloc_surface(ctx, 128, 128, GC200_FMT_ABGR8888, 0, &src) < 0) {
            fprintf(stderr, "alloc failed at iter %d\n", i);
            gc200_close(ctx);
            return 1;
        }
        uint32_t *sp = (uint32_t *)src.virt;
        sp[0] = 0xFF112233U;
        gc200_sync_surface(ctx, &src, GC200_SYNC_TO_DEVICE);

        gc200_begin(ctx);
        gc200_set_dest(ctx, &dst);
        gc200_fill_rect(ctx, 0, 0, 640, 480, 0xFF000000U, GC200_BLEND_NONE);
        gc200_blit(ctx, &src, 0, 0, 10, 10, 16, 16, GC200_BLEND_NONE, 255, 0x00FFFFFFU);
        if (gc200_flush(ctx) < 0) {
            fprintf(stderr, "flush failed at iter %d\n", i);
            errs++;
        }
        gc200_sync_surface(ctx, &dst, GC200_SYNC_FROM_DEVICE);
        uint32_t got = ((uint32_t *)((uint8_t *)dst.virt + 10 * dst.stride))[10];
        if (got != 0xFF112233U) {
            fprintf(stderr, "mismatch iter %d: got 0x%08x\n", i, got);
            errs++;
        }
        gc200_free_surface(ctx, &src);
        gc200_free_surface(ctx, &dst);
    }
    gc200_close(ctx);
    printf("GC200_LEAK_TEST: 200/200 cycles (~260 MB churn), errors=%d\n", errs);
    return errs ? 1 : 0;
}
