# Chapter 6: Real-Time FFT Spectrum Analyzer Starter on STM32F769I-DISCO

## Overview

Clean starter project for Chapter 6 (`dsp/ch06-fft-disco`), adapted from the verified STM32F769I-DISCO audio skeleton in `dsp/ch02-convolution-disco`.

Configured as a **48 kHz** real-time audio pass-through skeleton (`BLOCK_SIZE = 512` samples, 10.67 ms/block) with onboard stereo PDM microphone capture (DFSDM1), 3.5 mm Line-In (`SAI1_Block_B` auto/manual switch), WM8994 headphone monitoring (`CN13`), Cortex-M7 `DWT->CYCCNT` cycle benchmarking, and `USART1` serial console—ready for adding windowed `arm_rfft_fast_f32` (512/1024/2048/4096), Chapter 6.9 peak frequency estimation, and LCD spectrum visualization in `Core/Src/app_fft.c`.

## Build & Flash

```bash
cmake --preset Release
cmake --build --preset Release
STM32_Programmer_CLI -c port=SWD -w build/Release/ch06-fft-disco.elf -v -rst
```

## Serial Console Controls (`USART1` 115200 8N1)

| Key | Action |
| --- | --- |
| `m` | Toggle headphone monitor pass-through (also mapped to blue **USER** button) |
| `i` | Cycle input source (`Auto` → `PDM Mic` → `Line-In`) |
| `+` / `-` | Adjust headphone volume (±5) |
| `p` | Print CPU load, input peak, and overrun count |
| `h` | Print help menu |
