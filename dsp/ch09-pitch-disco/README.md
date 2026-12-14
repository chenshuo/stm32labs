# Chapter 9: Real-Time Pitch Shifting Starter on STM32F769I-DISCO

## Overview

Clean starter project for Chapter 9 (`dsp/ch09-pitch-disco`), adapted from the verified STM32F769I-DISCO audio skeleton in `dsp/ch02-convolution-disco`.

Configured as a **32 kHz** real-time audio pass-through skeleton (`BLOCK_SIZE = 256` samples, 8.00 ms/block) with onboard stereo PDM microphone capture (DFSDM1), 3.5 mm Line-In (`SAI1_Block_B` auto/manual switch), WM8994 headphone monitoring (`CN13`), Cortex-M7 `DWT->CYCCNT` cycle benchmarking, and `USART1` serial console—ready for adding the dual-read-pointer ring-buffer pitch shifter (Fairbanks rotating-head principle / frequency-lowering prototype) in `Core/Src/app_pitch.c`.

## Build & Flash

```bash
cmake --preset Release
cmake --build --preset Release
STM32_Programmer_CLI -c port=SWD -w build/Release/ch09-pitch-disco.elf -v -rst
```

## Serial Console Controls (`USART1` 115200 8N1)

| Key | Action |
| --- | --- |
| `m` | Toggle headphone monitor pass-through (also mapped to blue **USER** button) |
| `i` | Cycle input source (`Auto` → `PDM Mic` → `Line-In`) |
| `+` / `-` | Adjust headphone volume (±5) |
| `p` | Print CPU load, input peak, and overrun count |
| `h` | Print help menu |
