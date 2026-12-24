# Chapter 4: Real-Time 7-Band IIR Equalizer on STM32F769I-DISCO

## Overview

This lab implements a real-time **48 kHz stereo 7-band IIR graphic/parametric equalizer** on the **STM32F769I-DISCO** board with an interactive **800×480 capacitive touchscreen UI**.

Each band is a second-order IIR biquad section designed online using the **Robert Bristow-Johnson (RBJ) Audio EQ Cookbook** closed-form equations and executed via ARM CMSIS-DSP `arm_biquad_cascade_df2T_f32`. Dragging any slider on the touchscreen (or adjusting gains over UART) updates the 5 biquad coefficients in microseconds and redraws the exact composite magnitude response $|H(e^{j\omega})| = \prod_{k=0}^{6}|H_k(e^{j\omega})|$ in real time.

Audio is processed in blocks of 256 stereo frames (5.33 ms), with one 7-stage DF2T cascade per channel.

## Bands

| Band | Center Frequency | Filter Type | Q / Slope | Gain Range |
| --- | ---: | --- | ---: | --- |
| 1 | 125 Hz | Low-Shelf | `S = 0.707` | −12 to +12 dB |
| 2 | 250 Hz | Peaking EQ | `Q = 1.414` | −12 to +12 dB |
| 3 | 500 Hz | Peaking EQ | `Q = 1.414` | −12 to +12 dB |
| 4 | 1 kHz | Peaking EQ | `Q = 1.414` | −12 to +12 dB |
| 5 | 2 kHz | Peaking EQ | `Q = 1.414` | −12 to +12 dB |
| 6 | 4 kHz | Peaking EQ | `Q = 1.414` | −12 to +12 dB |
| 7 | 8 kHz | High-Shelf | `S = 0.707` | −12 to +12 dB |

## Hardware

- **Board**: STMicroelectronics **STM32F769I-DISCO** (STM32F769NIH6, ARM Cortex-M7 @ 216 MHz)
- **Display & Touch**: 4-inch **800×480 MIPI-DSI LCD** (`OTM8009A`/`NT35510`) + **FT6x06 capacitive touchscreen**
- **Audio Input** (auto-switching):
  - **3.5 mm Line-In jack** (`CN14` / `AUDIO IN`, true stereo) via WM8994 ADC → `SAI1_Block_B`
  - **Onboard stereo PDM MEMS microphones** via `DFSDM1` (mixed to mono)
  - Automatically switches to **Line-In** when signal exceeds `-36 dBFS` for ~96 ms, and falls back to **PDM Mic** after ~3 s of silence (or override with `INPUT` button / UART `i`).
- **Audio Output**: **3.5 mm headphone jack** (`CN13` / `AUDIO OUT`) via WM8994 DAC (`SAI1_Block_A`, default volume `60`)
- **Serial Console**: **USART1** via ST-LINK Virtual COM Port (`115200 8N1`)

## Build & Flash

```bash
cmake --preset Release
cmake --build --preset Release
STM32_Programmer_CLI -c port=SWD -w build/Release/ch04-eq-disco.elf -v -rst
```

## How to Test

1. Connect headphones to the **3.5 mm AUDIO OUT** jack, and optionally plug a phone or PC into the **3.5 mm AUDIO IN (Line-In)** jack playing music.
2. Drag any of the **7 vertical sliders** on the touchscreen to boost or cut each band (`±12 dB`), or tap the bottom buttons (`BYPASS`, `FLAT`, `BASS`, `VOCAL`, `V-SHAPE`, `INPUT`).
3. Watch the composite frequency response curve update live in the upper panel while listening to the audio change in real time.
4. You can also control everything over UART (`115200 8N1`):

| Key | Action |
| --- | --- |
| `1` – `7` | Select band (`125 Hz` … `8 kHz`) |
| `u` / `d` | Adjust selected band `+1` / `-1 dB` (`U` / `D` for `±3 dB`) |
| `b` | Toggle EQ ON / BYPASS (also blue `USER` button) |
| `0` | Reset all bands to Flat (`0 dB`) |
| `p` | Cycle presets (`Flat`, `Bass Boost`, `Vocal Presence`, `V-Shape`, `Telephone`) |
| `i` | Cycle input source (`Auto`, `PDM Mic`, `Line-In`) |
| `+` / `-` | Adjust headphone volume (`±5`) |
| `s` / `h` | Print status / help |
| `t` | Toggle color theme (`DARK` / white print-ready `LIGHT`; also tap top bar) |

## Pixel-Exact Screenshots (No Camera Needed)

```bash
# White-background print-ready EQ screenshot from any preset or custom 7-band gains
python3 tools/render_eq.py eq_vshape_light.png --preset vshape --theme light
python3 tools/render_eq.py eq_custom_light.png --gains "8,4,-3,-5,2,6,4" --theme light

# Or capture directly from a connected board over ST-LINK SWD
python3 ../common/dump_fb.py board_screenshot.png
```
