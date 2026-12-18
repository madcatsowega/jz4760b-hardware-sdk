# JZ4760B Hardware SDK & Drivers (RS-97 Plus / RetroFW 2.3+)

For years, the **Ingenic JZ4760B** inside the Anbernic RS-97 Plus (and related RetroFW handhelds) was treated as a simple single-core 600 MHz MIPS CPU with a software framebuffer. Underneath the hood, however, sits a surprisingly capable heterogeneous SoC:

- A **second 330 MHz XBurst1 MIPS32r1 coprocessor (AUX / VPU core)** with its own **MXU 1.0 SIMD** unit, **60 KB of zero-wait local SRAM**, and a **369 MB/s bidirectional 2D-DMA engine (`VPUTLB` + `DMAGP1`)**
- A **197 MHz Vivante GC200 2D GPU** with hardware alpha blending, stretch blits, 9-tap separable filtering, and 4×4 Bayer dithering

This repository contains the **open-source Linux 2.6.31.3 kernel drivers**, **C userspace libraries**, **bare-metal AUX coprocessor firmwares**, **silicon verification benchmarks**, and the **empirically verified JZ4760B register & errata guide** built for [**RetroFW 2.3+**](https://github.com/madcatsowega/retrofw-2.3-plus).

---

## What's Included

| Directory | Contents |
|---|---|
| [`docs/JZ4760B_SILICON_MAP.md`](docs/JZ4760B_SILICON_MAP.md) | Complete hardware-verified register map for `VPUTLB` (`0x13240000`), `DMAGP0`/`DMAGP1` 2D-DMA engines, AUX SRAM layout (`TCSM0`/`TCSM1`/SRAM), Base MXU 1.0 ISA constraints, `cpu_idle()` erratum, and bus safety rules. |
| [`aux/kmod/`](aux/kmod/) | **`jz_aux.ko`** (`/dev/jz_aux`) — Linux 2.6.31.3 kernel driver for the 330 MHz AUX core, `VPUTLB` + `DMAGP1` setup, contiguous DDR2 DMA allocator, zero-copy `get_user_pages()` scatter-gather pinning (up to 96 MB), yieldable background owners, and `/proc/jz_aux_stat` utilization telemetry. |
| [`aux/lib/`](aux/lib/) & [`aux/audio/`](aux/audio/) | **`libjzaux.a`** (core control, firmware upload, DMA/page-pinning API) and **`libjzaux_audio.a`** (44.1 kHz / 22.05 kHz 4-op FM MIDI synth + hall reverb offloaded to AUX with a `SCHED_IDLE` anti-idle guard). |
| [`aux/firmware/`](aux/firmware/) | Reference bare-metal AUX firmwares: PS1 Hybrid SPU/MDEC/GPU (`pcsx_hybrid_fw.c`), SNES S-DSP & S-PPU (`snes_dsp_fw.c`, `snes_hybrid_fw.c`), Eldrith atmospheric lighting/fog/synth (`eldrith_aux_fw.c`), and `crt0.S` + linker scripts (`TCSM1 @ 0xF4000000`). |
| [`gc200/kmod/`](gc200/kmod/) | **`gc200.ko`** (`/dev/gc200`) — Linux 2.6.31.3 kernel driver for the Vivante GC200 2D GPU (PE 2.0, hardware MMU, IRQ completion, `/proc/gc200_stat` load counter). |
| [`gc200/lib/`](gc200/lib/) | **`libgc200.a`** — Userspace command-stream library with solid fills, blits, stretch blits, Porter-Duff alpha blending, **9-tap hardware filter blits** (`gc200_filter_blit`, `gc200_blur_upscale`), **4×4 Bayer dithering** (`gc200_set_dither`), and PE2D barriers. |
| `aux/probe/`, `gc200/probe/`, `*/bench/` | Hardware bring-up probes and silicon self-tests (`aux_test`, `aux_dma_test`, `gc200_bench`, `gc200_filter_test`, `gc200_leak_test`). |

---

## Requirements

- **Hardware:** Anbernic RS-97 Plus (`hwvariant=5b`, Ingenic JZ4760B) or compatible JZ4760B RetroFW handheld.
- **Firmware:** [**RetroFW 2.3+**](https://github.com/madcatsowega/retrofw-2.3-plus) running [**RetroFW Kernel+**](https://github.com/madcatsowega/retrofw-kernel-plus) (Linux 2.6.31.3). Both `jz_aux.ko` and `gc200.ko` are pre-installed and auto-loaded at boot on RetroFW 2.3+.
- **Toolchain (for building from source):**
  - Userspace libraries & bare-metal AUX firmwares: RetroFW 2.3 GCC 11.2 (`mipsel-RetroFW-linux-uclibc-gcc`) or [**rs97-zig-sdk**](https://github.com/madcatsowega/rs97-zig-sdk)
  - Kernel modules (`jz_aux.ko`, `gc200.ko`): RetroFW kernel toolchain + configured `retrofw-kernel-plus` tree

---

## Quick Start (Prebuilt SDK Bundle)

Prebuilt kernel modules (`jz_aux.ko`, `gc200.ko`), static libraries (`libjzaux.a`, `libjzaux_audio.a`, `libgc200.a`), and headers are attached to the [**GitHub Releases**](https://github.com/madcatsowega/jz4760b-hardware-sdk/releases) page.

To link against the libraries in a RetroFW 2.3+ C/C++ project:

```bash
mipsel-RetroFW-linux-uclibc-gcc -O2 -mips32 -mhard-float \
  -I/path/to/include my_app.c \
  -L/path/to/lib -lgc200 -ljzaux -lpthread -lm -o my_app
```

---

## Key Silicon Guardrails (Read Before Developing)

Every rule below was discovered and verified directly on JZ4760B silicon (see [`docs/JZ4760B_SILICON_MAP.md`](docs/JZ4760B_SILICON_MAP.md) for full register details):

1. **AUX vs. `cpu_idle()` Erratum:** Never call `usleep()` / `nanosleep()` on Core 0 while the AUX core is running unless a `SCHED_IDLE` anti-idle guard thread is active — Linux's `cpu_idle()` MIPS `wait` instruction corrupts a running AUX pipeline.
2. **No Direct AUX DDR2 Access:** The AUX core cannot load/store DDR2 directly (reads return `0`). Use `TCSM1` (`0xF4000000`, 32 KB, 1-cycle zero-wait) for hot loops and stream DDR2 tiles via `VPUTLB` (`0x13240000`) + `DMAGP1` (`0x13220000`) at up to 369 MB/s.
3. **DMAGP1 Bus Safety:** Always initialize `VPUTLB` (with bit 6 global enable on `TLB[0]`) before starting DDR2 transfers, verify `(GP_DCS & 0x4) != 0`, and **never** write `0x2` to `GP_DCS` (wedges AHB1).
4. **Base MXU 1.0 ISA Only:** JZ4760B implements Base MXU 1.0 (`Q8MAC`, `Q8MUL`, `D16MUL`, `Q16ADD`, etc.) — MXU-enhance ops (`S32AND`, `S32OR`, `S32XOR`) are not present.

---

## Projects Powered by This SDK

- [**RetroFW 2.3+**](https://github.com/madcatsowega/retrofw-2.3-plus) & [**rs97-zig-sdk**](https://github.com/madcatsowega/rs97-zig-sdk)
- [**PCSX4All+**](https://github.com/madcatsowega/pcsx4all-plus) — Dual-core AUX GPU + SPU + MDEC acceleration
- [**PocketSNES+**](https://github.com/madcatsowega/pocketsnes-plus) — Offloaded AUX S-DSP + MXU tile blitters
- [**E-Reader+**](https://github.com/madcatsowega/ereader-plus) — Dual-core real-time Kokoro neural TTS + GC200 page rendering
- [**ZAngband+**](https://github.com/madcatsowega/zangband-plus) & [**FrogComposband+**](https://github.com/madcatsowega/frogcomposband-retrofw) — GC200-accelerated 2.5D tiles & UI overlays

---

## License

- Kernel modules (`aux/kmod/`, `gc200/kmod/`, `*/probe/`): **GPL-2.0** (Linux kernel module license)
- Userspace libraries (`libjzaux`, `libjzaux_audio`, `libgc200`), reference firmwares, and documentation: **MIT** (Vivante register header definitions in `gc200/include/*.xml.h` are derived from the open-source Etnaviv / Mesa Rnndb project under MIT).

---

## About This Project

This is a personal hobby project built for my own RS-97 Plus using AI-assisted workflows, with all features and builds tested on real hardware. I'm sharing it as-is in case others find it useful, but I'm not accepting pull requests or providing ongoing support / issue triage. Feel free to fork the repository and adapt it however you like!
