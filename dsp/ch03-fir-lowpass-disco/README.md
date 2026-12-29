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
- **Compiler flags.** `CMakeLists.txt` compiles `Core/Src/app_fir.c` with `-O2` and `CMSISDSP` (`-DARM_MATH_LOOPUNROLL`) with the `CMSISDSP_OPT` cache variable (default `-O2`), in both `Debug` and `Release` presets.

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
| `r` | Re-run DWT FIR kernel benchmark (`128`/`257` taps x `CMSIS_F32` / `CMSIS_Q15` / `NAIVE_C`, coefficients in Flash and in DTCM) |
| `p` | Print FIR kernel cycles, total cycles, and input peak |
| `h` | Print help menu |

The blue **USER** button also cycles through modes `0` -> `1` -> `2`.

## Measured Performance

Measured on **STM32F769NIH6 @ 216 MHz** (`I-Cache ON`, `D-Cache OFF`) using `DWT->CYCCNT` with IRQs disabled around one `B = 256`-sample block after a 256-sample warm-up. At `fs = 22,050 Hz` the real-time budget is **2,507,755 cycles/block** (`11.61 ms`). The benchmark runs with the coefficients in Flash and again with a copy in DTCM RAM; `-O2` / `-Os` is the optimization level of CMSIS-DSP only (`app_fir.c`, which contains `NAIVE_C`, is always `-O2`).

Cycles per 256-sample block (cycles per tap per sample in parentheses):

| Filter | Kernel | `-O2`, Flash | `-O2`, DTCM | `-Os`, Flash | `-Os`, DTCM |
| --- | --- | ---: | ---: | ---: | ---: |
| LPF 128 taps | `CMSIS_F32` (`arm_fir_f32`) | 106,638 (3.25) | 78,032 (2.38) | 86,018 (2.63) | 57,410 (1.75) |
| LPF 128 taps | `CMSIS_Q15` (`arm_fir_q15`) | 161,694 (4.93) | 106,465 (3.25) | 122,901 (3.75) | 90,630 (2.77) |
| LPF 128 taps | `NAIVE_C` (2-loop `f32`) | 462,394 (14.11) | 233,525 (7.13) | 462,401 (14.11) | 233,512 (7.13) |
| BPF 257 taps | `CMSIS_F32` (`arm_fir_f32`) | 212,263 (3.23) | 155,314 (2.36) | 170,866 (2.60) | 113,924 (1.73) |
| BPF 257 taps | `CMSIS_Q15` (`arm_fir_q15`) | 317,439 (4.82) | 205,579 (3.12) | 239,183 (3.64) | 174,905 (2.66) |
| BPF 257 taps | `NAIVE_C` (2-loop `f32`) | 920,171 (13.99) | 464,508 (7.06) | 920,173 (13.99) | 464,482 (7.06) |

Key observations:

- **Coefficient reads from Flash dominate `NAIVE_C`**: copying the coefficients to DTCM halves its time with no code change (about 7 extra cycles per coefficient read from Flash).
- **`arm_fir_f32` hides most of that cost** by computing 8 outputs at a time, so each coefficient is read once per 8 multiply-adds.
- **`-Os` beats `-O2` for `arm_fir_f32`** by 19-27%: the `-O2` inner loop contains extra register-to-register `vmov` instructions.
- **`CMSIS_Q15` is slower than `CMSIS_F32`** in all four configurations. Its four 64-bit accumulators take 8 integer registers; the `-O2` inner loop accesses the stack 7 times per 4 taps, and the stack is outside DTCM.

To build with a different CMSIS-DSP optimization level:

```bash
cmake --preset Release -B build/Release-Os -DCMSISDSP_OPT=-Os
cmake --build build/Release-Os
```

