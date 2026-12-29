# Chapter 3: Real-Time Telephone-Band FIR Filter on STM32F769I-DISCO

## Overview

Companion real-time FIR audio lab for Chapter 3 (`Sections 3.1.2, 3.4.2 & 3.7.1`, `dsp/ch03-fir-lowpass-disco`) on **STM32F769I-DISCO** at **22.05 kHz** (`BLOCK_SIZE = 256` samples, 11.61 ms/block), supporting three listening modes matching Experiments 3.1.2 and 3.4.2:

- **`0` - Dry pass-through** (bypass)
- **`1` - 3.4 kHz Low-Pass** (128-tap equiripple Parks-McClellan, 0-3.4 kHz passband, >=62.4 dB stopband attenuation above 4.0 kHz)
- **`2` - 300-3400 Hz Band-Pass** (257-tap equiripple Parks-McClellan, <=100 Hz / >=3.6 kHz stopband >=42.9 dB attenuation)

In addition, press **`e`** over UART to switch FIR implementations on the fly and compare `DWT->CYCCNT` filter kernel cycles:
- `CMSIS_F32` (`arm_fir_f32`, Cortex-M7 `VFMA.F32`)
- `CMSIS_Q15` (`arm_fir_q15`, Armv7E-M 16-bit SIMD `SMLALD` with 64-bit accumulator)
- `NAIVE_C` (straightforward C loop)

## Hardware

- **Board**: **STM32F769I-DISCO** (`STM32F769NIH6`, Cortex-M7 @ 216 MHz, I-Cache enabled, D-Cache disabled)
- **Input** (switches automatically, or press `i`): onboard stereo PDM microphones, or the 3.5 mm Line-In jack (`CN6`) when its signal exceeds about `-36 dBFS`.
- **Output**: 3.5 mm headphone jack (`CN7`). Wear headphones to avoid acoustic feedback.
- **Listening Tip**: If you wear headphones and speak into the onboard microphone yourself, your own voice still reaches your ears directly via bone conduction, which masks the low-pass dulling effect while the digital buffering delay feels like slight reverb. To clearly hear the low-pass and band-pass contrast, feed music with rich high- and low-frequency content (e.g., from a phone or laptop) into the 3.5 mm Line-In (`CN6`).

## Implementation Notes

- **TX-driven DMA, dual SPSC FIFOs & non-blocking UART.** `SAI1_Block_A` TX half/full DMA callbacks drive block processing (`22,050 Hz`, `BLOCK_SIZE = 256`, `11.61 ms` per block). Both `DFSDM1` PDM microphone RX (`g_mic_fifo`) and `DMA2_Stream4` IRQ-driven `SAI1_Block_B` Line-In RX (`g_line_fifo`) push completed blocks into 4-slot lock-free SPSC ring FIFOs (with excess-block trimming so latency stays centered at 1 block). `BSP_AUDIO_IN_Init()` runs before `BSP_AUDIO_OUT_Init()` so `PLLI2S` is never restarted while `SAI1`/`WM8994` are active. Console logging uses an interrupt-driven non-blocking `USART1` TX ring buffer (`dsp/common/disco_uart_tx.h`) so prints never cause audio overruns.
- **SAI1 I2S-64 timing & WM8994 configuration.** `SAI1_Block_A` uses falling-edge TX strobing (`CKSTR=1`) and `64/32` I2S framing to match synchronous slave `SAI1_Block_B` bit-for-bit and satisfy WM8994 `DACDAT1` hold timing. `codec_configure_linein()` sets WM8994 Line-In to linear unity gain (`0x18`/`0x1A = 0x010B`, `0x29`/`0x2A = 0x0020`, `0x410 = 0x1800`, `0x440 = 0x0000`, `0x400`/`0x401 = 0x01C0`) and enables `128x` high-performance ADC/DAC oversampling (`0x0620 = 0x0003`); these fixes are also applied in the shared `bsp/` drivers.
- **Compiler flags.** `CMakeLists.txt` compiles both `CMSISDSP` (`-DARM_MATH_LOOPUNROLL`) and `Core/Src/app_fir.c` with `-O2` so all three FIR kernels are compared under the same optimization level across `Debug` and `Release` presets.

## Regenerating Coefficients

```bash
python3 tools/gen_fir_coeffs.py
```

Generates `Core/Inc/fir_coeffs.h` using `scipy.signal.remez()` at `fs = 22050` Hz in time-reversed CMSIS-DSP order (with one trailing zero appended to the 257-tap Q15 band-pass array as required by `arm_fir_init_q15()`).

## Build & Flash

```bash
cmake --preset Release
cmake --build --preset Release
STM32_Programmer_CLI -c port=SWD -w build/Release/ch03-fir-lowpass-disco.elf -v -rst
```

Requires initialized submodules (`git submodule update --init --recursive` for `third_party/CMSIS-DSP`).

## Serial Console Controls (`USART1` 115200 8N1)

| Key | Action |
| --- | --- |
| `0` | Dry pass-through (bypass) |
| `1` | 3.4 kHz Low-Pass (128 taps) |
| `2` | 300-3400 Hz Band-Pass (257 taps) |
| `e` | Cycle FIR engine (`CMSIS_F32` -> `CMSIS_Q15` -> `NAIVE_C`) |
| `i` | Cycle input source (`Auto` -> `PDM Mic` -> `Line-In`) |
| `+` / `-` | Adjust headphone volume (+/-5) |
| `r` | Re-run DWT FIR kernel benchmark (`128`/`257` taps x `CMSIS_F32` / `CMSIS_Q15` / `NAIVE_C`) |
| `p` | Print FIR kernel cycles, total cycles, and input peak |
| `h` | Print help menu |

The blue **USER** button also cycles through modes `0` -> `1` -> `2`.

## Measured Performance

Measured on **STM32F769NIH6 @ 216 MHz** (`I-Cache ON`, `D-Cache OFF`, `arm-none-eabi-gcc -O2 -mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard`, `CMSIS-DSP` with `-DARM_MATH_LOOPUNROLL`) using `DWT->CYCCNT` with IRQs disabled around one `B = 256`-sample block after a 256-sample warm-up. At `fs = 22,050 Hz`, the real-time budget is **2,507,755 cycles/block** (`9,795.9 cycles/sample`, `11.61 ms`).

| Filter | Kernel | Cycles / 256 | Time / Block (us) | Cycles / Sample | Cycles / Tap | 22.05 kHz CPU % | vs. NAIVE_C |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| LPF 128 taps | `CMSIS_F32` (`arm_fir_f32`) | 106,652 | 493.8 | 416.6 | 3.25 | 4.25% | 4.3x |
| LPF 128 taps | `CMSIS_Q15` (`arm_fir_q15`) | 158,411 | 733.4 | 618.8 | 4.83 | 6.32% | 2.9x |
| LPF 128 taps | `NAIVE_C` (2-loop `f32`) | 462,381 | 2140.7 | 1806.2 | 14.11 | 18.44% | 1.0x |
| BPF 257 taps | `CMSIS_F32` (`arm_fir_f32`) | 226,548 | 1048.8 | 885.0 | 3.44 | 9.03% | 4.1x |
| BPF 257 taps | `CMSIS_Q15` (`arm_fir_q15`, 258t) | 309,096 | 1431.0 | 1207.4 | 4.70 | 12.33% | 3.0x |
| BPF 257 taps | `NAIVE_C` (2-loop `f32`) | 920,168 | 4260.0 | 3594.4 | 13.99 | 36.69% | 1.0x |

Key observations:

- **4.1x-4.3x speedup at identical multiply count**: Under the exact same `-O2` flags and `float32` arithmetic, `arm_fir_f32` (`3.25-3.44 cyc/tap`) beats the straightforward two-loop `NAIVE_C` (`13.99-14.11 cyc/tap`) by more than 4x. Its 8-way output unrolling holds 8 independent FPU accumulators (`acc0..acc7`) in registers, hiding `VFMA.F32` latency and cutting Flash coefficient fetches by 8x (crucial with D-Cache off).
- **Why `CMSIS_F32` beats `CMSIS_Q15` here (~1.4x-1.5x faster)**: Although `arm_fir_q15` uses `SMLALD` (two 16x16 MACs per instruction), its four 64-bit accumulators consume 8 general-purpose registers (limiting unrolling to 4 outputs), require `PKHBT` repacking for misaligned sample pairs, and fetch Flash coefficients twice as often as `arm_fir_f32` with D-Cache disabled.
- **Linear tap scaling**: Doubling filter length from 128 to 257 taps scales cycle counts linearly across all three kernels (`cyc/tap` stays flat within ~5%).
- **Real-time headroom**: Even the 257-tap band-pass filter uses only `9.03%` CPU with `CMSIS_F32` (`12.33%` with `CMSIS_Q15`, `36.69%` with `NAIVE_C`), leaving ample margin inside the `11.61 ms` block budget.

<details>
<summary>Raw serial benchmark output (<code>USART1 115200 8N1</code>)</summary>

```text
=== STM32F769I-DISCO Chapter 3 Real-Time Telephone FIR Filter ===
fs=22050 Hz, B=256 (11.61 ms), LPF=128 taps, BPF=257 taps
PLEASE WEAR HEADPHONES (3.5 mm jack) to avoid acoustic feedback!

=== Chapter 3 FIR Kernel Benchmark (B=256 @ 216 MHz, fs=22050 Hz, -O2) ===
  LPF 128t  CMSIS_F32 (arm_fir_f32) : 106652 cyc |  416.6 cyc/samp | 3.25 cyc/tap |  4.25%
  LPF 128t  CMSIS_Q15 (arm_fir_q15) : 158411 cyc |  618.8 cyc/samp | 4.83 cyc/tap |  6.32%
  LPF 128t  NAIVE_C   (2-loop f32)  : 462381 cyc | 1806.2 cyc/samp | 14.11 cyc/tap | 18.44%
  BPF 257t  CMSIS_F32 (arm_fir_f32) : 226548 cyc |  885.0 cyc/samp | 3.44 cyc/tap |  9.03%
  BPF 257t  CMSIS_Q15 (arm_fir_q15) : 309096 cyc | 1207.4 cyc/samp | 4.70 cyc/tap | 12.33%
  BPF 257t  NAIVE_C   (2-loop f32)  : 920168 cyc | 3594.4 cyc/samp | 13.99 cyc/tap | 36.69%
===========================================================================
```

</details>
