# Chapter 3: Real-Time Telephone-Band FIR Filter on STM32F769I-DISCO

## Overview

Real-time Chapter 3 FIR audio lab (`dsp/ch03-fir-lowpass-disco`) on STM32F769I-DISCO at **22.05 kHz** (`BLOCK_SIZE = 256` samples, 11.61 ms/block), supporting three listening modes matching Experiments 3.1.2 and 3.4.2:

- **`0` — Dry pass-through** (bypass)
- **`1` — 3.4 kHz Low-Pass** (128-tap equiripple Parks–McClellan, 0–3.4 kHz passband, >=62.4 dB stopband attenuation above 4.0 kHz)
- **`2` — 300–3400 Hz Band-Pass** (257-tap equiripple Parks–McClellan, <=100 Hz / >=3.6 kHz stopband >=42.9 dB attenuation)

In addition, press **`e`** over UART to switch FIR implementations on the fly and compare `DWT->CYCCNT` filter kernel cycles:
- `CMSIS_F32` (`arm_fir_f32`, Cortex-M7 `VFMA.F32`)
- `CMSIS_Q15` (`arm_fir_q15`, Armv7E-M 16-bit SIMD `SMLALD` with 64-bit accumulator)
- `NAIVE_C` (straightforward C loop)

## Hardware

- **Input** (switches automatically, or press `i`): onboard stereo PDM microphones, or the 3.5 mm Line-In jack (`CN14`) when its signal exceeds about `-36 dBFS`.
- **Output**: 3.5 mm headphone jack (`CN13`). Wear headphones to avoid acoustic feedback.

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

## Serial Console Controls (`USART1` 115200 8N1)

| Key | Action |
| --- | --- |
| `0` | Dry pass-through (bypass) |
| `1` | 3.4 kHz Low-Pass (128 taps) |
| `2` | 300–3400 Hz Band-Pass (257 taps) |
| `e` | Cycle FIR engine (`CMSIS_F32` → `CMSIS_Q15` → `NAIVE_C`) |
| `i` | Cycle input source (`Auto` → `PDM Mic` → `Line-In`) |
| `+` / `-` | Adjust headphone volume (±5) |
| `p` | Print FIR kernel cycles, total cycles, and input peak |
| `h` | Print help menu |

The blue **USER** button also cycles through modes `0` → `1` → `2`.
