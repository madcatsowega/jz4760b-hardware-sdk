# Ingenic JZ4760B Silicon Map & Hardware Findings (RS-97 Plus)

> **Ground Truth Reference:** Every physical address, register bit-field, bus topology rule, silicon erratum, and bandwidth measurement below has been **empirically verified on real JZ4760B silicon** (`RS-97 Plus`, `hwvariant=5b`, RetroFW 2.4+ / Kernel+ #12) via dedicated kernel probes (`aux_probe.ko`, `mdmac_probe.ko`, `dmagp0_probe.ko`) and live emulator workloads.

---

## 1. Chip Architecture Overview

| Block | Clock / Domain | Details |
|---|---|---|
| **Main CPU (Core0)** | `CCLK` = 660 MHz default (`240..816 MHz` safe atomic scaling via `/proc/jz/clock`) | MIPS32r1 XBurst1, 16 KB L1 I$ + 16 KB L1 D$, **Base MXU 1.0 SIMD** |
| **AUX / VPU Core (Core1)** | `HCLK` = `CCLK / 2` (330 MHz @ 660 MHz; 210 MHz @ 420 MHz idle) | Second XBurst1 MIPS32r1 core on AHB1, **own Base MXU 1.0 SIMD**, **60 KB zero-wait local SRAM**, **cannot directly load/store DDR2** — uses **`DMAGP1` (`0x13220000`) + `VPUTLB` (`0x13240000`)** for **258–369 MB/s** 2D hardware DMA! |
| **2D GPU (Vivante GC200)** | Independent `PLL1 / 2` = **197 MHz** | `ChipModel=0x0200`, PE 2.0, 4 KB HW MMU, IRQ 6, exposed via `/dev/gc200` |
| **DDR2 Memory** | 128 MB (`0x00000000`–`0x07FFFFFF`) | Main system RAM on AHB0 |
| **IPU + LCDC** | AHB0 | Hardware YUV/RGB565 scaler (up to 800×600) + Dual-OSD (`OSD0` + `OSD1`) |

---

## 2. Verified Physical Memory Map (AHB0 / AHB1 / AHB2 / CPM)

### CPM (Clock, Power & Reset) — `0x10000000` (`KSEG1 0xB0000000`)

| Offset | Register | Key Bits (Silicon Verified) |
|---|---|---|
| `+0x04` | `CPM_LCR` | Bit 30 = `LCR_PDAHB1` (clear to `0` to power ON AHB1/VPU); Bit 26 = `LCR_PDAHB1S` (poll until `0` after clearing bit 30); Bits 1:0 = `LPM` (`00` = IDLE) |
| `+0x20` | `CPM_CLKGR0` | Bit 25 = `CLKGR0_MDMA` (`0` = ungate) |
| `+0x28` | `CPM_CLKGR1` | Bit 11 = `AUX`, Bit 10 = `OSD`, Bit 9 = `GPU` (GC200), Bit 7 = `AHB1`, Bit 6 = `CABAC`, Bit 5 = `SRAM`, Bit 4 = `DCT`, Bit 3 = `ME`, Bit 2 = `DBLK`, Bit 1 = `MC`, Bit 0 = `BDMA` (`0` = ungate) |

### AHB0 Bus — `0x13000000` (`KSEG1 0xB3000000`)

| Physical Base | Module | Silicon Notes |
|---|---|---|
| `0x13000000` | `HARB0` | AHB0 bus arbiter (`MDMA0=7, MDMA1=8, MDMA2=9`) |
| `0x13020034` | `DDR_STRIDE` | Optional DDR controller stride reg (not required for standard `GP1` 2D-DMA) |
| `0x13030000` | `MDMAC` | 3-channel memory-copy DMAC. **AHB0/AHB2 ONLY** — `mdmac_probe.ko` proved it **cannot** access AHB1 `TCSM0`/`TCSM1`, and AUX **cannot** reach `0x13030000`. |
| `0x13040000` | `GC200` | Vivante GC200 2D GPU (`gc200.ko` / `/dev/gc200`) |
| `0x13050000` | `LCDC` | LCD Controller (Dual-OSD `OSD0` + `OSD1`) |
| `0x13080000` | `IPU` | Hardware Image Processing Unit / Scaler |

### AHB1 Bus (VPU / AUX Subsystem) — `0x13200000` (`KSEG1 0xB3200000`)

| Physical Base | AUX Address | Size | Module | Silicon Verification Status |
|---|---|---|---|---|
| `0x13200000` | `0x13200000` | 4 KB | `HARB1` | AHB1 arbiter (reads `0x00000000` after reset; note JZ4760B does **not** put `VPU_GLBC`/`VPUTLB` here — unlike JZ4770/JZ4780!) |
| `0x13210000` | `0x13210000` | 4 KB | **`DMAGP0`** | **AHB1-local 2D DMA (`TCSM0 ↔ TCSM1`)**. Verified `errs=0` (`5–6 µs` / 256 B). **Cannot reach DDR2** (`errs=64`, destination untouched). |
| `0x13220000` | `0x13220000` | 4 KB | **`DMAGP1`** | **FULL BIDIRECTIONAL `DDR2 ↔ TCSM1` 2D HARDWARE DMA!** Verified `errs=0` from BOTH Main CPU and **directly from the AUX core**! Up to **369 MB/s**! |
| `0x13230000` | `0x13230000` | 4 KB | `DMAGP2` | **NOT PRESENT / NOT IDLE on JZ4760B** (`GP2_DCS` reads `0x00000000`; `GP2` was added in JZ4760E/JZ4770). Do not start transfers on `GP2`. |
| **`0x13240000`** | `0x13240000` | 4 KB | **`VPUTLB`** | **CRITICAL UNDOCUMENTED JZ4760B BLOCK!** 8-entry TLB translating AHB1→AHB0 (DDR2) addresses for `DMAGP1` (and MC/DBLK). Must be programmed before any `DMAGP1` DDR2 transfer! |
| `0x13250000` | `0x13250000` | 4 KB | `MC` | Motion Compensation engine |
| `0x13260000` | `0x13260000` | 4 KB | `ME` | Motion Estimation engine |
| `0x13270000` | `0x13270000` | 4 KB | `DEBLK` | H.264/MPEG4 Deblocking filter |
| `0x13280000` | `0x13280000` | 4 KB | `IDCT` | Hardware IDCT |
| `0x13290000` | `0x13290000` | 4 KB | `CABAC` | Entropy decoder |
| **`0x132A0000`** | `0x132A0000` | 4 KB | **`AUX_CTRL`** | AUX Core reset/start/mailbox control (`+0x00 CTRL`, `+0x10 AUX_MSG_ACK`, `+0x14 AUX_MSG`, `+0x18 CORE_MSG_ACK`, `+0x1C CORE_MSG`) |
| **`0x132B0000`** | `0x132B0000` | **16 KB** | **`TCSM0`** | Zero-wait SRAM (`0x0000`–`0x3FFF`). Shared between Main CPU and AUX. |
| **`0x132C0000`** | **`0xF4000000`** (or `0x132C0000`) | **32 KB** | **`TCSM1`** | Zero-wait SRAM (`0x0000`–`0x7FFF`; `0x8000` mirrors `0x0000`). AUX boots from `0xF4000000` (= `TCSM1+0x0000`). **Both `TCSM1` physical `0x132Cxxxx` and `DMAGP1` target this SRAM.** |
| **`0x132D0000`** | `0x132D0000` | **12 KB** | **`SRAM`** | Zero-wait contiguous SRAM (`0x0000`–`0x2FFF`; `jz_aux.ko` probes 8×4 KB pages → `bmp=0x07`, 12 KB contiguous). Used for `/proc/jz_aux_stat` telemetry + mailbox/scratch. |

> **Total Verified Zero-Wait Local AUX SRAM:** `16 KB (TCSM0) + 32 KB (TCSM1) + 12 KB (SRAM)` = **60 KB**.

---

## 3. `VPUTLB` (`0x13240000`) — Exact Bit Layout (Silicon Verified!)

Without programming `VPUTLB` (`0x13240000`), **every `DMAGP1` DDR2 transaction silently misses and moves 0 bytes**.

There are **8 entries** at `0x13240000 + entry * 4` (`entry = 0..7`):

```
Bit 31..22 : VTAG  (10 bits) = virtual_addr  >> 22  (4 MB granularity)
Bit 21..12 : PTAG  (10 bits) = physical_addr >> 22  (4 MB granularity)
Bit 11..7  : 0
Bit 6      : GLOBAL_EN (1 bit) — MUST be set to 1 on entry 0!
             (Silicon readback proved bit 6 sticks ONLY on TLB[0]:
              TLB[0]=0x00000047, TLB[1]=0x02008007, TLB[2]=0x04010007, TLB[3]=0x06018007)
Bit 5..3   : 0
Bit 2..1   : PSIZE (2 bits): 0 = 4 MB, 1 = 8 MB, 2 = 16 MB, 3 = 32 MB
Bit 0      : VALID (1 bit):  1 = valid, 0 = invalid
```

### Identity-Mapping All 256 MB Physical DDR2 (`0x00000000`–`0x0FFFFFFF`)
```c
#define VPUTLB_PHYS_BASE 0x13240000UL
#define PSIZE_32M        3U
#define VPUTLB_VAL(valid, psize, vtag, ptag) \
    ((((u32)(valid) & 1U) << 0) | (((u32)(psize) & 3U) << 1) | (1U << 6) | \
     (((u32)(ptag) & 0x3FFU) << 12) | (((u32)(vtag) & 0x3FFU) << 22))

for (int i = 0; i < 8; i++) {
    u32 tag = ((u32)i * 0x02000000U) >> 22;  /* 32 MB step */
    writel(VPUTLB_VAL(1, PSIZE_32M, tag, tag), vputlb + i * 4);
}
```
> **Note:** On JZ4760B, `VPUTLB` translates `DMAGP1` DDR2 addresses even when identity-mapped (`vtag == ptag`). All 128 MB of RS-97 Plus RAM (`0x00000000`–`0x07FFFFFF`) is covered by entries `0..3` (and `0..7` covers the full 256 MB low physical window).

---

## 4. `DMAGP0` (`0x13210000`) & `DMAGP1` (`0x13220000`) — Registers & 2D Descriptors

### Channel Capabilities (Silicon Verified)
* **`DMAGP0` (`0x13210000`)**: `TCSM0 ↔ TCSM1` only (pure AHB1).
* **`DMAGP1` (`0x13220000`)**: **`DDR2 ↔ TCSM1`** (full bidirectional 2D strided DMA, controllable by **Main CPU or AUX core**).
* **`DMAGP2` (`0x13230000`)**: Not present on JZ4760B (`DCS = 0x00000000`).

### Register Map (Mirrored every `0x10` bytes)
| Offset | Name | Description |
|---|---|---|
| `+0x00` | `GP_DHA` | **Descriptor Head Address** — physical address of 4-word node in `TCSM1` (e.g. `0x132C7F00`). |
| `+0x04` | `GP_DCS` | **Control / Status**: Write **`0x1`** to start transfer. Poll bit 2 (**`0x4` = `ENDF`**): `1` = idle/done, `0` = busy. |
| `+0x08` | `GP_GAT` | Clock gate / control (13-bit mask `0x1FFF`; leave `0`). |

> [!CAUTION]
> **STRICT BUS-SAFETY GUARDRAILS FOR `DMAGP0/1` (Silicon Proven):**
> 1. **NEVER write `0x2` to `GP_DCS`** — wedges AHB1 until reboot!
> 2. **ALWAYS check `(readl(gp + GP_DCS) & 0x4) != 0`** (engine idle) before writing `GP_DHA` or starting a transfer.
> 3. **NEVER issue same-SRAM `TCSM0 → TCSM0`** or invalid `GP2` transfers.
> 4. Perform one dummy read (e.g., `readl(gp + GP_DHA)`) after writing `GP_DCS = 1` before polling `GP_DCS & 0x4`, to avoid sampling a stale `ENDF=1` on the launch cycle (or append a 4-byte linked flag-write node to TCSM1 as Ingenic codecs do for async polling).

### 4-Word 2D-DMA Descriptor Node (16 Bytes, 4-Byte Aligned in `TCSM1`)
| Word | Offset | Field | Encoding |
|---|---|---|---|
| 0 | `+0x00` | `TSA` | Source physical address (`0x0xxxxxxx` DDR2 or `0x132Cxxxx` TCSM1) |
| 1 | `+0x04` | `TDA` | Destination physical address (`0x132Cxxxx` TCSM1 or `0x0xxxxxxx` DDR2) |
| 2 | `+0x08` | `STRD` | `(TYP<<30) \| ((TST & 0x3FFF)<<16) \| ((FRM & 3)<<14) \| (TDT & 0x3FFF)`<br>• `TYP = 0` (word), `1` (byte), `2` (halfword)<br>• `TST` = source row stride in bytes<br>• `FRM` = DDR page opt (`0`=normal, `1`=1K, `2`=2K, `3`=4K)<br>• `TDT` = destination row stride in bytes |
| 3 | `+0x0C` | `UNIT` | `((TAG & 1)<<31) \| ((TRN & 0x7FFF)<<16) \| (NUM & 0xFFFF)`<br>• `TAG = 0` (`LK`, chain continues to next 16B node), `1` (`UL`, last node)<br>• `TRN` = row width in bytes (bytes transferred per row)<br>• `NUM` = total bytes transferred (`TRN * rows`) |

### Silicon-Measured `DMAGP1` 2D PS1 VRAM Strip Throughput (`dmagp0_probe.ko` v4)
Measured at **420/210 MHz idle clock** (scales ~1.57× higher at **660/330 MHz gameplay clock**!):

| Transfer (2D Strided `2048 B ↔ row_bytes`) | Bytes/Strip | Pull (`DDR2 → TCSM1`) | Push (`TCSM1 → DDR2`) | Errors |
|---|---|---|---|---|
| **`320×16` RGB555** (`TRN=640`, `NUM=10240`, `FRM=NML`) | 10,240 B | **39.9 µs** (**257 MB/s**) | **28.2 µs** (**363 MB/s**) | **0** |
| **`320×16` RGB555** (`TRN=640`, `NUM=10240`, `FRM=2K`) | 10,240 B | **39.6 µs** (**258 MB/s**) | **28.3 µs** (**362 MB/s**) | **0** |
| **`512×16` RGB555** (`TRN=1024`, `NUM=16384`, `FRM=NML`) | 16,384 B | **61.0 µs** (**268 MB/s**) | **44.4 µs** (**369 MB/s**) | **0** |
| **`512×16` RGB555** (`TRN=1024`, `NUM=16384`, `FRM=2K`) | 16,384 B | **61.4 µs** (**267 MB/s**) | **44.6 µs** (**368 MB/s**) | **0** |
| **AUX-Core-Triggered `GP1`** (`DDR2 → TCSM1`, 256 B) | 256 B | **< 1 µs** (`sig=0xA0B1C2D3`) | — | **0** |

**Implication for Half-Screen AUX GPU:**
* Full `320×120` half-screen (7.5 strips = 76.8 KB): **0.51 ms** pull+push at 420 MHz → **~0.32 ms** at 660 MHz!
* Full `512×120` half-screen (7.5 strips = 122.9 KB): **0.79 ms** pull+push at 420 MHz → **~0.50 ms** at 660 MHz!
* Because `DMAGP1` runs asynchronously on AHB0/AHB1 while AUX executes from `TCSM1` and Main CPU executes from L1/DDR2, **the AUX core can pull/push DDR2 buffers directly with zero Main CPU stalls**.

---

## 5. AUX Core (`0x132A0000`) & `cpu_idle()` Erratum

### Boot & Control Sequence (`jz_aux.ko`)
1. Ungate `CPM_CLKGR1` (`AUX | AHB1 | SRAM`, plus `BDMA/MC/DBLK/DCT/CABAC/OSD` if using `DMAGP1`/`VPUTLB`) and clear `CPM_LCR.PDAHB1` (wait `PDAHB1S == 0`).
2. Hold AUX in reset: `writel(AUX_CTRL_SW_RESET (0x1), 0x132A0000)`.
3. Load firmware binary into `TCSM1` (`0x132C0000`), linked at `0xF4000000` (AUX executes directly from `0xF4000000`).
4. Issue `wmb()`, then release AUX: `writel(AUX_CTRL_NMI_RESETS | AUX_CTRL_NMI (0x6), 0x132A0000)`.
5. Before powering off or unloading: assert `AUX_CTRL_SW_RESET (0x1)` first.

### Critical Silicon Erratum: Main CPU `cpu_idle()` MIPS `wait` Corrupts Active AUX Core
* **Root Cause:** When the Main CPU enters Linux `cpu_idle()` (triggered by `usleep()`, `nanosleep()`, `SDL_WaitEvent()`, blocking `read()`/`write()` on SD/CDROM, or `ioctl` sleeps) while the AUX core is actively executing, the MIPS `wait` instruction (`LCR_LPM_IDLE`) glitches/halts the AUX pipeline.
* **Required Mitigations (Both Silicon-Proven):**
  1. **Synchronous/Emulation Loops (`PCSX4All+`):** Call `pcsx_aux_flush()` before EVERY potential sleep site: pause menu (`GameMenu()`), frame-limiter `wait_ticks()` / `usleep()`, blocking audio `feed()`, and blocking CD-ROM `CDR_readTrack()`.
  2. **Async Background Audio Threads (`EasyRPG+` `libjzaux_audio.c`):** NEVER spin-wait inside a `nice -20` SDL audio thread (starves the main thread by 45%+ CPU). Instead, pair `usleep(1000)` with a **`SCHED_IDLE` (`policy = 5`) anti-idle guard thread** that is ONLY runnable while `aux_busy == 1` (0% CPU when main thread is busy; prevents `cpu_idle()` if main thread sleeps mid-job; blocks on condvar when AUX is idle).

### AUX Memory & Cache Rules
* AUX CPU loads/stores **ONLY** reach AHB1 local SRAM (`TCSM0` `0x132B0000`, `TCSM1` `0xF4000000`/`0x132C0000`, `SRAM` `0x132D0000`) and AHB1 MMIO (`DMAGP0/1`, `VPUTLB`, `AUX_CTRL`). Direct AUX CPU loads/stores to DDR2 return `0`.
* `DMAGP1` transfers go directly to/from **physical DDR2** (bypassing Main CPU L1 D-cache!). Any DDR2 buffer shared between Main CPU (cached) and `DMAGP1` must use proper cache maintenance (`dma_cache_wback_inv` / `cacheflush`) or disjoint cache-line regions (e.g., Main CPU writes `y: 0..119`, AUX+`DMAGP1` writes `y: 120..239`, Main CPU invalidates bottom half before IPU/LCD blit!).
* **Linux 2.6 Contiguous DMA Fragmentation Rule (Silicon-Proven in `E-Reader+`):** Requesting a single `4 MB` (`order:10`) buffer via `jz_aux_dma_alloc()` frequently fails (`page allocation failure. order:10, mode:0x80d0`) once an SDL2 + FreeType/GC200 app has fragmented DDR2. Always split large AUX buffers across `jz_aux.ko`'s `JZ_AUX_MAX_DMA_BUFS = 4` independent slots at **`<= 1 MB` (`order:8`, with `512 KB` `order:7` fallback)** — `VPUTLB` identity-maps all DDR2 so `DMAGP1` seamlessly reads/writes across separate physical slots! Even further (proven in `E-Reader+ v0.5.2`): when live DDR2 fragmentation drops all 4 slots to `512 KB`, combine `X` and `Y` into a single 50/50 shared `Slot 0` (`>= 256 KB` each) with `T <= 128` chunking so Slots 1..3 retain `>= 1.5 MB` (`1,084 KB Q8 + 223 KB D16`), preventing live `d16=0` starvation!

---

## 6. Base MXU 1.0 SIMD Rules (Both Main CPU & AUX Core)

* Both Main CPU and AUX Core implement **Ingenic Base MXU 1.0** (`16 × 32-bit` `xr1..xr15` + `xr0=0` + `xr16=MXU_CR`).
* Enable MXU via `S32I2M xr16, 1` (`.word 0x7008042f`). RetroFW Kernel+ #12 saves/restores MXU registers across context switches in `thread_info`.
* **NOT SUPPORTED on JZ4760B (MXU-enhance only — illegal/NOP on JZ4760B):** `S32AND`, `S32OR`, `S32XOR`.
* **VERIFIED on JZ4760B silicon (`errs=0`):** `S32I2M`, `S32M2I`, `S32LDD`, `S32STD`, `S32LDI`, `S32SDI`, `Q16ADD`, `Q16ACC`, `Q16SLL`, `Q16SLR`, `D16MAX`, `D16MIN`, `D16MUL`, `D16MAC`, `Q8ADD`, `Q8MUL`, `Q8MAC`, `Q8MULSU`, `S32ALN`, `S32ALNI`, `S32SFL`, `D32SLL`, `D32SLR`, `D32ADD`, `D32ASUM`.
* **Measured Silicon Neural MAC Throughput (420 MHz idle `IDLE_CPU`, `N=320`, `errs=0, RC=0`):**
  * `S32LDI + D16MAC_AA_WW` (`signed 16×16 → 32-bit` in-register): **`205.5 MMAC/s`** @ 420 MHz (`~323 MMAC/s` @ 660 MHz Core 0 + `~162 MMAC/s` @ 330 MHz AUX = **`~485 MMAC/s` dual-core**; **10× faster** than MIPS32r1 HW FPU `20.6 MFLOP/s`!).
  * `S32LDI + Q8MAC_AA` (`u7×u7 → 16-bit` 1-ch): **`203.6 MMAC/s`** @ 420 MHz (`errs=0`); **`2×3` register-blocked `Q8MAC_AA` (`u6×u7`, draining 6 channels every 32 elements / 192 MACs, `mxu_gemm_2x3_q8_u6u7_asm`)**: **`266.2–294.7 MMAC/s` @ 420 MHz idle (`+25%` to `+95.8%` faster than `4ch D16MAC` on real `Micro-Voca`/`Tiny-Voca` GEMMs, scaling to `~467 MMAC/s` @ 666 MHz Core 0 + `~233 MMAC/s` @ 333 MHz AUX = `~700 MMAC/s` dual-core, `errs=0`!)** — cuts weight & activation memory in half (`1 B` vs `2 B`), doubles `TCSM1` tile widths on AUX (`co_tile=18, t_tile=18` @ `C_in=512`), supports **asymmetric per-frame `u6 [0..63]`** (doubling post-GELU resolution from 31→64 levels for free with exact affine correction, verified **`0/149,400`** & **`0/173,400`** bit-exact Core 0 vs AUX diffs on `Kokoro Nano` v2.4!), and achieves **`< 1.0×` RTF (`~0.97–0.98×`)** on `Micro-Voca` (`0/84,480` diffs) and **`1.523×` (`bm_george`) / `1.622×` (`bf_emma`) / `1.627×` (`af_heart`) @ 420 MHz → `0.969×` raw / `0.907–0.955×` effective (w/ 500 ms sentence pause) @ 660 MHz at 100% speed** on `Kokoro Nano` (`3.27M`) via **zero-copy cached DMA `X` & `Y` + early 3.5 MB DMA pre-reserve + L1-hot `TextSide` attention + empirically swept `72% Q8 / 68% D16` dual-core AUX split across all 30 Q8 + 10 D16 layers (`-43.1%` GEMM time vs Core 0!)**! Silicon-proven MIPS32 uClibc guardrails: avoid `libm` `erff`/`expf`/`logf`/`sinf`/`cosf`/`lrintf` + C++11 thread-safe `static` LUT atomic guards + column-major cache-thrashing loops + simultaneous multi-stage vector retention (immediate buffer release cut peak RAM `~35 MB → ~7 MB`, eliminating `ramzswap0` stalls!). Because Core 0 handles 100% of quantization, dequantization, and GELU while 330 MHz AUX executes pure 1-cycle `TCSM1` GEMMs, the true wall-clock sweet spot is **`~72%` AUX / `~28%` Core 0** (NOT 50/50!). Also ALWAYS enable MXU (`S32I2M xr16, 1`, `.word 0x7008042f`) per thread (`SIGILL` `RC=132` otherwise!).
  * **Dual-Core Neural Conv1D Coprocessor (`E-Reader+` `TinyTTS`, unified `tiny_aux_fw.bin`, `4,528 B` in `TCSM1`, `RC=0`):** Sharing pure-integer `mxu_conv1d_4ch_batch_asm` / `mxu_conv1d_2ch_batch_asm` (zero FPU, `mult+mfhi` fixed-point scaling, `DMAGP1` tile streaming) across Core 0 (`k=3 + k=11`, `66.7%` MACs) and AUX (`k=7`, `33.3%` MACs) empirically proved the exact `66.7% / 33.3%` split beats `52.4%` and `47.6%` by 21% (`14.89 s` @ 420 MHz / `~9.5 s` @ 660 MHz for `3.26 s` speech).
  * **Dual-Core Neural GEMM Coprocessor & `TCSM1` vs `TCSM0` Latency Discovery (`E-Reader+` `micro-voca-english` + `tiny-voca`, `OP_GEMM_I32`, `RC=0`, `0/69,632` & `0/59,136` bit diffs):** On the AUX core, **`TCSM1` (`0xF4000000`) is 1-cycle zero-wait while `TCSM0` (`0x132B0000`) crosses AHB1 with wait states**! Moving the `10 KB` weight tile out of `TCSM0` directly into `TCSM1` alongside `X_tile` (`10 KB`) and `Y_tile` (`3.75 KB`, pushed via 2D strided `DMAGP1`) cut `tiny-voca` total latency by **`-1,475 ms`** and let `210 MHz` AUX absorb **`45%` of total chip GEMM workload** (`tiny-voca`: `6.55 s` @ 420 MHz / `~4.17 s` @ 660 MHz; `micro-voca`: `4.74–5.63 s` @ 420 MHz / `~3.0–3.5 s` @ 660 MHz for `2.63–2.90 s` 24 kHz speech). Also empirically verified on JZ4760B MIPS32r1: (a) lean **Radix-2 FFT** beats Radix-4 (Radix-4 overflows the 16-register FPU into stack spills, costing +286 ms), and (b) **single-head L1-hot Core 0 MXU SDPA** beats 4-head DMA SDPA AUX offload by 319 ms because `214 KB/head` DMA copies outweigh `2.6M` L1-resident `Q@K^T` MACs!
* Always cross-check hand-encoded opcodes against `/home/sean/retrofw-dev/kernel-tools/opt/mipseltools-gcc412-glibc261/mipsel-linux/include/jz_mxu.h` and `mxu_as`, and run a bit-exact silicon self-test before deploying.

---

## 7. Vivante GC200 (`0x13040000`) & Compiler Findings

* **GC200 (`/dev/gc200`, `ChipModel=0x0200`, `rev=0x4510`, `feat=0x602c768a`, `mf0=0x00399fff`):** Independent 197 MHz clock (`PLL1/2`), IRQ 6, PE 2.0 2D blitter/alpha/fill (`4.7×` speedup on 640×480+alpha in SDL2). Best for 2D blits/compositing/transitions; poor fit for 16-bit tile PPUs (no CLUT/bitplanes/subtract/Z-buffer + DDR2 cache flush overhead).
* **GC200 9-Tap Hardware Filter (`HOR_FILTER_BLT` / `VER_FILTER_BLT`) — Silicon-Verified (`gc200_filter_test`, `errs=0`, `RC=0`):**
  * **Masked Register Polarity (CRITICAL):** All `*_MASK` bits in `VIVS_DE_VR_CONFIG` (`0x1294`) and `VIVS_DE_VR_CONFIG_EX` (`0x12E4`) are **active-HIGH write-disable masks** (`0` = apply field, `1` = mask/ignore!). Trigger with `VIVS_DE_VR_CONFIG = START_HORIZONTAL_BLIT (0x0)` or `START_VERTICAL_BLIT (0x1)` (mask bit `0x8` = `0`) and `VR_CONFIG_EX = FILTER_TAP(9) | VERTICAL_LINE_WIDTH_AUTO` (mask bits = `0`).
  * **Kernel Table (`VIVS_DE_FILTER_KERNEL(0)` at `0x1800`):** `17` subpixel phases (`0..16`, `frac = p/32`, hardware-mirrored around `0.5`) × `9` signed Q2.14 taps (`153` int16 = `77` 32-bit words; exact DC sum `16384` per phase).
  * **Opaque-Only Filter Pass:** On GC200 rev `0x4510`, `HOR_FILTER_BLT` / `VER_FILTER_BLT` always writes opaquely (ignores `ALPHA_CONTROL` / `BLEND_MOD` / `BLEND_ADD`). For deferred lighting/bloom, run 2-pass H+V 9-tap (with a 6-word PE2D `FLUSH_CACHE(COLOR|PE2D)` + `SEMAPHORE(FE→PE)` + `STALL` barrier between passes) into a scratch surface, then composite via `gc200_stretch_blit(..., GC200_BLEND_MOD / BLEND_ADD / BLEND_ALPHA)`.
  * **4×4 Bayer Ordered Dithering (`PE_DITHER_LOW = 0x6E4CA280`, `PE_DITHER_HIGH = 0x5D7F91B3`):** Eliminates dark RGB565 lighting gradient banding in hardware.
  * **Zero-Copy AUX `DMAGP1` → GC200 Handoff:** Because `gc200.ko` passes physical addresses `< 0x80000000` straight through without MMU translation, uncached DDR2 buffers allocated via `jz_aux_dma_alloc()` can be wrapped via `gc200_wrap_external()` and read directly by GC200 with zero CPU copies and zero D-cache flushes!
* **16 KB L1 I-Cache Compiler Sensitivity:**
  * **`PocketSNES+`:** **GCC 7.3.0** + PGO beats GCC 11.2.0 by +12.1% on Kirby SA-1; **NEVER use `-flto`** (I-cache thrashing).
  * **`PCSX4All+`:** **GCC 11.2.0** + 5-game headless PGO beats GCC 7.3.0 PGO (`.text = 947 KB` vs `968 KB`; faster `gpu_unai` across all tested games; +7.2–7.4% FPS over no-PGO).

---

## 8. USB OTG MUSB HDRC (`0x13440000`, IRQ 21) — Endpoint & Composite Gadget Map

Empirically probed via live `/dev/mem` read of `0x13440000` (`CONFIG_USB_MUSB_HDRC=y`, `CONFIG_MUSB_PIO_ONLY=y`, `dyn_fifo=0`, `MUSB_FLAT_OFFSET`):

* **Silicon Capabilities:** `EPINFO = 0x55` (**5 TX + 5 RX non-EP0 hardware endpoints**), `RAMINFO = 0x6b`, separate non-shared TX/RX FIFOs (`is_shared_fifo = false` on EP1–EP5).
* **Hardwired Silicon FIFO Sizes (`MUSB_FIFOSIZE`):**
  * `EP0`: 64 B control
  * `EP1`: TX `512 B` / RX `512 B`
  * `EP2`: TX `512 B` / RX `512 B`
  * `EP3`: TX `512 B` / RX `4096 B`
  * `EP4`: TX `64 B` / RX `64 B`
  * `EP5`: TX `8 B` / RX `8 B`
* **Verified Composite Gadget (`g_ether.ko` = Single-Config CDC-NCM 1.0 + Read-Only `RS97-DOCK` Mass Storage):**
  * **Windows `usbccgp.sys` Single-Config Requirement:** Windows 10/11 (x64 & ARM64) ONLY auto-loads `usbccgp.sys` (USB Generic Parent) when **`bNumConfigurations == 1`** and **`bConfigurationValue == 1`** (multi-config `bNumConfigurations == 2` prevents `usbccgp.sys` from loading and hides the composite drive!).
  * **Why CDC-NCM (`f_ncm.c`) Replaces Legacy RNDIS (`f_rndis.c`):** Microsoft's deprecated Windows 10/11 `usb80236.sys` RNDIS driver permanently freezes/drops the Bulk-IN pipe under sustained high-bandwidth video streaming (whereas Linux `rndis_host` holds `3.02 MB/s` cleanly). Custom Linux 2.6.31 **`f_ncm.c`** implements USB-IF **CDC-NCM 1.0** (`IAD 0x02/0x0D/0x00`, Data Alt 0 + Alt 1, `NTB16 4096 B`, Windows 11-compliant `wNdpInDivisor = wNdpOutDivisor = 4`, multi-datagram RX unwrap, and 4-byte zero NTB pad to avoid 512-byte ZLP ambiguity) — binding Microsoft's modern inbox **`usbncm.sys`** on Windows 10/11 (x64 & ARM64), **`cdc_ncm.ko`** on Linux, and native NCM on macOS with zero drivers!
  * Uses VID:PID `1d6b:0108` (`bcdDevice 7.16`, serial `RS97PLUS-04`), `bDeviceClass 0xEF/0x02/0x01`, and `f_ro_msc.c` (`0x08/0x06/0x50` w/ EVPD `0x80`/`0x83`, `REPORT_LUNS`, `READ CAPACITY(16)`, BOT Reset).
  * Live verified simultaneous endpoint allocation: CDC-NCM (`EP1 IN/OUT` bulk 512 B + `EP2 IN` int 16 B) + RO-MSC (`EP3 IN` + `EP2 OUT` bulk 512 B) — **`3.07 MB/s` sustained** (`15.43 MB` in `5.03 s`, `0` TX/RX errors) + HTTP portal + read-only MBR+FAT16 `RS97-DOCK` drive concurrently.
* **RetroFW Storage → Charger `ifstate` Caveat:** Stock `/usr/bin/retrofw` runs `rmmod g_ether` on Storage mode without `ifdown usb0`, leaving stale `usb0=usb0` in `/var/run/ifstate` so subsequent `ifup usb0` silently skips bringing `usb0` up (causing host `NETDEV WATCHDOG: transmit queue 0 timed out`). Solved permanently with a tmpfs bind-mounted `eudev` rule (`98-usb0-up.rules` on `SUBSYSTEM=="net", KERNEL=="usb0", ACTION=="add"`).

---

## 9. System-Wide OSS Audio Tap via DMAC Ch6 (`0x13420100`) + AIC (`0x10020000`) + Internal DLV Codec

Empirically verified on real RS-97 Plus silicon (`rs97_streamd` v8.0, `32768/32768 B` zero-drop capture across `22050`/`44100 Hz` stereo S16_LE):

* **DMA Playback Channel:** `jz4760_i2s.c` always streams `/dev/dsp` playback over **DMAC Channel 6 (`0x13420100`, IRQ 52)** into `AIC_DR` (`0x10020034`) from a physically contiguous `GFP_DMA` ring allocated by `init_audio_node()` (`audio_head` + `audio_node[]` at 1 page before `node[0].phyaddr`, `listsize = 0x1000`, `stride = 4096..65536 B`).
  * `DSAR` (`+0x00`): live DDR2 source address; `DTCR` (`+0x08`): remaining transfer units (`DCMD` `+0x14` bits `[10:8]`: `3` = 16 B, `4` = 32 B); `DCCSR` (`+0x10`): bit 0 (`EN`) = active.
  * Because `jz4760_i2s.c` calls `dma_cache_wback_inv()` on the entire fragment *before* enabling DMAC Ch6 and locks that node until DMA completes, tapping `[node_phy .. DSAR + DTCR * unit)` via `/dev/mem` (`O_SYNC` uncached) on the first poll of each new node captures 100% of every fragment with zero overwrite race and zero kernel modification.
* **Live Format & Sample Rate Readback:**
  * `AIC_CR` (`0x10020004`): `M2S` (bit 11) or `CHANNEL` bits `[26:24] == 0` → mono (`1 ch`), else stereo (`2 ch`); `OSS` bits `[21:19] == 0` → 8-bit, else 16-bit.
  * Internal DLV codec `DLV_REG_CCR2` (reg `7`, read via `ICDC_RGADW` `0x100200A4` with `RGWR` bit 16 = `0` → `ICDC_RGDATA` `0x100200A8` bits `[7:4]`): exact index into `{96000, 48000, 44100, 32000, 24000, 22050, 16000, 12000, 11025, 8000}` Hz.
* **Speaker Mute Without Stopping DMA:** `/dev/mixer` `SOUND_MIXER_WRITE_VOLUME = 0` shuts down `HP_POWER_EN` + mutes DAC while keeping DMAC Ch6 & I2S streaming normally (restoring saved volume cleanly on unmute/disconnect).
