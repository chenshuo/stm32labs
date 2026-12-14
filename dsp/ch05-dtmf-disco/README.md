# Chapter 5: Real-Time DTMF Decoder Starter on STM32F769I-DISCO

## Overview

Clean starter project for Chapter 5 (`dsp/ch05-dtmf-disco`), adapted from the verified STM32F769I-DISCO audio skeleton in `dsp/ch02-convolution-disco`.

Currently configured as an **8 kHz** real-time audio pass-through skeleton (`BLOCK_SIZE = 128` samples, 16.0 ms/block) with onboard stereo PDM microphone capture (DFSDM1), 3.5 mm Line-In (`SAI1_Block_B` auto/manual switch), WM8994 headphone monitoring (`CN13`), Cortex-M7 `DWT->CYCCNT` cycle benchmarking, and `USART1` serial console control—ready for adding the 8+8-channel streaming Goertzel (`N = 205`) DTMF decoder in `Core/Src/app_dtmf.c`.

## Build & Flash

### Prerequisites

- `arm-none-eabi-gcc`, `cmake` (>= 3.22), and `ninja`
- Submodules initialized (`git submodule update --init --recursive`)
- Flashing tool (`STM32_Programmer_CLI` or `openocd`)

### Build

```bash
cmake --preset Release
cmake --build --preset Release
```

### Flash

```bash
STM32_Programmer_CLI -c port=SWD -w build/Release/ch05-dtmf-disco.elf -v -rst
```

## Serial Console Controls (`USART1` 115200 8N1)

| Key | Action |
| --- | --- |
| `m` | Toggle headphone monitor pass-through (also mapped to blue **USER** button) |
| `i` | Cycle input source (`Auto` → `PDM Mic` → `Line-In`) |
| `+` / `-` | Adjust headphone volume (±5) |
| `p` | Print current CPU load, input peak, and overrun count |
| `h` | Print help menu |
