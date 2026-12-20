# Chapter 5: Real-Time DTMF Decoder on STM32F769I-DISCO

## Overview

Real-time DTMF decoder (`dsp/ch05-dtmf-disco`) implementing Chapter 5's **7+7-channel streaming Goertzel** algorithm at **8 kHz** (`N = 205`, 50% overlap / 102-sample hop) with an **800×480 DSI LCD UI** on the STM32F769I-DISCO board:

- **Audio front-end**: 8 kHz capture from onboard stereo PDM microphones (`DFSDM1`) or 3.5 mm Line-In (`SAI1_Block_B` auto/manual switch), optional headphone monitor pass-through (`CN13`), and `DWT->CYCCNT` cycle benchmarking (`BLOCK_SIZE = 128`, 16.0 ms/block).
- **DTMF Goertzel decoder** ([dtmf_decoder.c](Core/Src/dtmf_decoder.c)):
  - 7 fundamental frequencies (`697, 770, 852, 941` Hz low group + `1209, 1336, 1477` Hz high group) and their 7 second harmonics (`1394..2954` Hz).
  - ITU-T Q.24-inspired level, selectivity (≥ 8 dB), twist (≤ 10 dB), energy-dominance (≥ 45%), toggleable 2nd-harmonic speech rejection (≤ −6 dB), and 2-hop debounce/inter-digit pause tracking.
- **Zero-flicker LCD UI** ([dtmf_ui.c](Core/Src/dtmf_ui.c)):
  - Top status bar showing input source, monitor status, CPU load, and live **2nd-Harm: ON/OFF** indicator.
  - 7 real-time dBFS energy bars split into **LOW GROUP (Row)** and **HIGH GROUP (Col)** with fast-attack/slow-decay smoothing, `-42 dBFS` threshold line, and active row+col highlight.
  - Lower panel displaying the last 14 decoded digits (`0–9`, `*`, `#`) rendered at 3× `Font24` (`51×72` px), highlighting the newest digit in gold.
- **LED indicator**: `LED_GREEN` lights while a valid DTMF key is actively detected.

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

## Controls (`USART1` 115200 8N1 & Blue USER Button)

| Input | Action |
| --- | --- |
| Blue **USER** button / `2` | Toggle 2nd-harmonic guard ON/OFF (compare voice false-trigger rejection) |
| `c` | Clear decoded digit history |
| `m` | Toggle headphone monitor pass-through |
| `i` | Cycle input source (`Auto` → `PDM Mic` → `Line-In`) |
| `+` / `-` | Adjust headphone volume (±5) |
| `p` | Print current CPU load, 7 tone dB levels, and history |
| `h` / `?` | Print help menu |
| `t` | Toggle color theme (`DARK` / white print-ready `LIGHT`) |

## Measured Performance (STM32F769I-DISCO @ 216 MHz)

At `fs = 8000 Hz`, `BLOCK_SIZE = 128` samples (`16.0 ms` = `3,456,000` cycles budget), `N = 205`, 50% overlap (`hop = 102`), PDM Mic + 2nd-harmonic guard ON, zero overruns (`ovr = 0`):

- **1 Goertzel frame triggered in block** (typical): `~54,000` cycles (`53,966`–`54,002`, **1.56% CPU**, `~0.25 ms`)
- **2 Goertzel frames triggered in block** (every ~4th block since `128 > 102`): `94,670` cycles (**2.73% CPU**, `~0.44 ms`)
- Net cost per 14-channel (7 fundamental + 7 2nd-harmonic) 205-point Goertzel frame + decision logic: **`~40,700` cycles (`~0.19 ms`)**.

## Live Board Screenshot

Captured directly from the STM32F769I-DISCO SDRAM framebuffer over ST-LINK SWD (`python3 ../common/dump_fb.py`) while decoding `10086#` via the onboard PDM microphone (`IN:MIC`, `2nd-Harm: ON`, `KEY: #` active with `941 Hz = -32 dB` and `1477 Hz = -37 dB` above the `-42 dBFS` threshold):

![Live STM32F769I-DISCO DTMF decoder decoding 10086#](ch05-dtmf-10086-lcd.png)

## Pixel-Exact Screenshots (No Camera Needed)

```bash
# Synthesize a DTMF sequence (or pass any .wav/.flac/.ogg recording) -> white-background PNG
python3 tools/render_wav.py "synth:13800138000*#" dtmf_light.png --theme light
python3 tools/render_wav.py dial.wav dtmf_dial.png --theme light

# Or capture directly from a connected board over ST-LINK SWD
python3 ../common/dump_fb.py board_screenshot.png
```
