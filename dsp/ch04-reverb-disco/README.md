# Chapter 4 Lab: Real-Time Stereo Schroeder IIR Reverb on STM32F769I-DISCO

## Overview

Companion hardware lab for Chapter 4 (`Section 4.6`, `dsp/ch04-reverb-disco`) implementing a real-time **22.05 kHz Stereo Schroeder & Damped IIR Reverb** on STM32F769I-DISCO. Running at the exact same `22,050 Hz` sample rate as Chapter 2's UPOLA convolution reverb (`dsp/ch02-convolution-disco`), it enables a direct side-by-side comparison between **FIR partitioned convolution** and **IIR feedback delay networks**:

- **Zero external SDRAM / zero precomputed IR tables**: all 12 stereo delay lines (`4+2` per channel) fit comfortably inside internal SRAM (~34 KB for delay buffers + ~11 KB framework = ~45 KB total out of 512 KB).
- **Exact Chapter 4 §4.6 Topology & Delays** (`schroeder_reverb.c`):
  - **Left channel**: 4 parallel feedback combs (`655, 818, 906, 964` samples, 29.7–43.7 ms) feeding 2 series allpass diffusers (`110, 37` samples, $g = 0.7$).
  - **Right channel**: stereo-decorrelated (+23 samples ≈ +1.04 ms) parallel network (`678, 841, 929, 987` combs + `133, 60` allpass).
- **Progressive Listening Modes (`0`–`4`)**:
  - `0` — **Dry Bypass**: original microphone / Line-In signal
  - `1` — **1 Comb Filter**: hear sparse echoes and distinct metallic resonance
  - `2` — **4 Parallel Combs**: denser echo tail, still granular on sharp claps
  - `3` — **Schroeder Classic** (`4 Combs + 2 Allpass`, default): smooth echo diffusion matching Section 4.6
  - `4` — **Damped Schroeder** (`4 LPF-Combs + 2 Allpass`): inserts a 1-pole low-pass filter inside each comb loop to simulate natural wall absorption of high frequencies

## Build & Flash

```bash
cmake --preset Release
cmake --build --preset Release
STM32_Programmer_CLI -c port=SWD -w build/Release/ch04-reverb-disco.elf -v -rst
```

## Controls (`USART1` 115200 8N1 & Blue USER Button)

| Input | Action |
| --- | --- |
| Blue **USER** button / `0`–`4` | Select reverb mode (`0`: Dry, `1`: 1-Comb, `2`: 4-Combs, `3`: Schroeder, `4`: Damped) |
| `t` / `T` | Decrease / Increase $T_{60}$ (`0.3 / 0.8 / 1.5 / 3.0 / 5.0 s`, default `1.5 s`) |
| `w` / `W` | Decrease / Increase Wet mix (`0 / 25 / 45 / 70 / 100 %`, default `45 %`) |
| `d` / `D` | Decrease / Increase HF Damping in Mode `4` (`0 / 25 / 45 / 65 / 80 %`, default `45 %`) |
| `s` | Toggle Stereo Spread (`ON` / `MONO`) |
| `z` | Zero all delay lines immediately (cut reverb tail) |
| `i` | Cycle input source (`Auto` → `PDM Mic` → `Line-In`) |
| `+` / `-` | Adjust headphone volume ±5 (default `75`, ~−10 dB) |
| `p` | Print current parameters, DWT DSP/total CPU load, input peak, and overrun count |
| `h` / `?` | Print help menu |
