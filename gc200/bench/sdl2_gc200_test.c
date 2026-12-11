#include <SDL.h>
#include <stdio.h>
#include <stdint.h>

int main(void) {
    if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_TIMER) < 0) {
        fprintf(stderr, "SDL_Init failed: %s\n", SDL_GetError());
        return 1;
    }
    int n = SDL_GetNumRenderDrivers();
    printf("SDL2 Render Drivers (%d):\n", n);
    for (int i = 0; i < n; ++i) {
        SDL_RendererInfo ri;
        SDL_GetRenderDriverInfo(i, &ri);
        printf("  [%d] %s flags=0x%x\n", i, ri.name, ri.flags);
    }
    SDL_Window *win = SDL_CreateWindow("GC200 SDL2", 0, 0, 640, 480, SDL_WINDOW_SHOWN);
    SDL_Renderer *ren = SDL_CreateRenderer(win, -1, SDL_RENDERER_ACCELERATED);
    if (!ren) {
        fprintf(stderr, "CreateRenderer ACCELERATED failed: %s\n", SDL_GetError());
        return 1;
    }
    SDL_RendererInfo info;
    SDL_GetRendererInfo(ren, &info);
    printf("ACTIVE SDL2 RENDERER: %s (flags=0x%x)\n", info.name, info.flags);

    SDL_Texture *tex = SDL_CreateTexture(ren, SDL_PIXELFORMAT_ABGR8888, SDL_TEXTUREACCESS_STATIC, 64, 64);
    uint32_t pix[64 * 64];
    for (int y = 0; y < 64; ++y)
        for (int x = 0; x < 64; ++x)
            pix[y * 64 + x] = (0xB0U << 24) | ((uint32_t)(y * 4) << 16) | ((uint32_t)(x * 4) << 8) | 0xE0U;
    SDL_UpdateTexture(tex, NULL, pix, 64 * 4);
    SDL_SetTextureBlendMode(tex, SDL_BLENDMODE_BLEND);

    Uint32 t0 = SDL_GetTicks();
    for (int f = 0; f < 60; ++f) {
        SDL_SetRenderDrawColor(ren, 16, 28, 56, 255);
        SDL_RenderClear(ren);
        for (int i = 0; i < 40; ++i) {
            SDL_Rect dst = { (i * 53 + f * 4) % 576, (i * 37 + f * 3) % 416, 64, 64 };
            SDL_RenderCopy(ren, tex, NULL, &dst);
        }
        SDL_RenderPresent(ren);
    }
    Uint32 dt = SDL_GetTicks() - t0;
    printf("SDL2 GC200 640x480 + 40 alpha sprites + vsync flip: 60 frames in %u ms (%.1f FPS)\n",
           dt, 60000.0 / (dt ? dt : 1));
    SDL_DestroyTexture(tex);
    SDL_DestroyRenderer(ren);
    SDL_DestroyWindow(win);
    SDL_Quit();
    return 0;
}
