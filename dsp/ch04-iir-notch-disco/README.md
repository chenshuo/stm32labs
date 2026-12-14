# Chapter 4: Real-Time IIR Notch & Howling Suppression Starter on STM32F769I-DISCO

## Overview

Clean starter project for Chapter 4 (`dsp/ch04-iir-notch-disco`), adapted from the verified STM32F769I-DISCO audio skeleton in `dsp/ch02-convolution-disco`.

Configured as a low-latency **22.05 kHz** real-time audio pass-through starter (`BLOCK_SIZE = 128` samples, 5.80 ms/block) with onboard stereo PDM microphone capture (DFSDM1), 3.5 mm Line-In (`SAI1_Block_B` auto/manual switch), adjustable digital loop gain (`g`/`G`), soft limiter (`tanhf` + `__SSAT`), Cortex-M7 `DWT->CYCCNT` benchmarking, and `USART1` console—ready for adding cascaded IIR notch slots and real-time FFT peak howling suppression in `Core/Src/app_iir.c`.

> **Safety Note**: When running the closed-loop microphone feedback experiment with a desktop speaker plugged into `CN13`, **do NOT wear in-ear headphones**.

## Build & Flash

```bash
cmake --preset Release
cmake --build --preset Release
STM32_Programmer_CLI -c port=SWD -w build/Release/ch04-iir-notch-disco.elf -v -rst
```

## Serial Console Controls (`USART1` 115200 8N1)

| Key | Action |
| --- | --- |
| `m` | Toggle output pass-through (also mapped to blue **USER** button) |
| `g` / `G` | Decrease / increase digital loop gain (`x0.8` / `x1.25`) |
| `i` | Cycle input source (`Auto` → `PDM Mic` → `Line-In`) |
| `+` / `-` | Adjust codec output volume (±5) |
| `p` | Print CPU load, loop gain, and input peak |
| `h` | Print help menu |
