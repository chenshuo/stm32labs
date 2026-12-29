# Chapter 4: Real-Time 7-Band IIR Equalizer on STM32F769I-DISCO

## Overview

This lab implements a real-time **48 kHz stereo 7-band IIR graphic/parametric equalizer** on the **STM32F769I-DISCO** board with an interactive **800x480 capacitive touchscreen UI**.

Each band is a second-order IIR biquad section designed online using the **Robert Bristow-Johnson (RBJ) Audio EQ Cookbook** closed-form equations and executed via ARM CMSIS-DSP `arm_biquad_cascade_df2T_f32`. Dragging any slider on the touchscreen (or adjusting gains over UART) updates the 5 biquad coefficients in microseconds and redraws the exact composite magnitude response $|H(e^{j\omega})| = \prod_{k=0}^{6}|H_k(e^{j\omega})|$ in real time.

Audio is processed in blocks of 256 stereo frames (5.33 ms), with one 7-stage DF2T cascade per channel.

## Bands

| Band | Center Frequency | Filter Type | Q / Slope | Gain Range |
| --- | ---: | --- | ---: | --- |
| 1 | 125 Hz | Low-Shelf | `S = 0.707` | -12 to +12 dB |
| 2 | 250 Hz | Peaking EQ | `Q = 1.414` | -12 to +12 dB |
| 3 | 500 Hz | Peaking EQ | `Q = 1.414` | -12 to +12 dB |
| 4 | 1 kHz | Peaking EQ | `Q = 1.414` | -12 to +12 dB |
| 5 | 2 kHz | Peaking EQ | `Q = 1.414` | -12 to +12 dB |
| 6 | 4 kHz | Peaking EQ | `Q = 1.414` | -12 to +12 dB |
| 7 | 8 kHz | High-Shelf | `S = 0.707` | -12 to +12 dB |

## Hardware

- **Board**: STMicroelectronics **STM32F769I-DISCO** (STM32F769NIH6, ARM Cortex-M7 @ 216 MHz)
- **Display & Touch**: 4-inch **800x480 MIPI-DSI LCD** (`OTM8009A`/`NT35510`) + **FT6x06 capacitive touchscreen**
- **Audio Input** (auto-switching):
  - **3.5 mm Line-In jack** (`CN6`, true stereo) via WM8994 ADC -> `SAI1_Block_B`
  - **Onboard stereo PDM MEMS microphones** via `DFSDM1` (mixed to mono)
  - Automatically switches to **Line-In** when signal exceeds `-36 dBFS` for ~96 ms, and falls back to **PDM Mic** after ~3 s of silence (or override with `INPUT` button / UART `i`).
- **Audio Output**: **3.5 mm headphone jack** (`CN7`) via WM8994 DAC (`SAI1_Block_A`, default volume `60`)
- **Serial Console**: **USART1** via ST-LINK Virtual COM Port (`115200 8N1`)

## Build & Flash

```bash
cmake --preset Release
cmake --build --preset Release
STM32_Programmer_CLI -c port=SWD -w build/Release/ch04-eq-disco.elf -v -rst
```

## How to Test

1. Connect headphones to the **3.5 mm AUDIO OUT** jack, and optionally plug a phone or PC into the **3.5 mm AUDIO IN (Line-In)** jack playing music.
2. Drag any of the **7 vertical sliders** on the touchscreen to boost or cut each band (`+/-12 dB`), or tap the bottom buttons (`BYPASS`, `FLAT`, `BASS`, `VOCAL`, `V-SHAPE`, `INPUT`).
3. Watch the composite frequency response curve update live in the upper panel while listening to the audio change in real time.
4. You can also control everything over UART (`115200 8N1`):

| Key | Action |
| --- | --- |
| `1` - `7` | Select band (`125 Hz` ... `8 kHz`) |
| `u` / `d` | Adjust selected band `+1` / `-1 dB` (`U` / `D` for `+/-3 dB`) |
| `b` | Toggle EQ ON / BYPASS (also blue `USER` button) |
| `0` | Reset all bands to Flat (`0 dB`) |
| `p` | Cycle presets (`Flat`, `Bass Boost`, `Vocal Presence`, `V-Shape`, `Telephone`) |
| `i` | Cycle input source (`Auto`, `PDM Mic`, `Line-In`) |
| `+` / `-` | Adjust headphone volume (`+/-5`) |
| `s` / `h` | Print status / help |
| `t` | Toggle color theme (`DARK` / white print-ready `LIGHT`; also tap top bar) |

## Live Board Screenshot

Captured directly from the STM32F769I-DISCO SDRAM framebuffer over ST-LINK SWD (`python3 ../common/dump_fb.py`) in light print theme with custom V-shape gains (`+7, +3, -3, -6, -2, +4, +7 dB`, `1 kHz` band selected, `CPU 6.2%`):

![Live STM32F769I-DISCO 7-band IIR equalizer](ch04-eq-vshape-lcd.png)

## Pixel-Exact Screenshots (No Camera Needed)

```bash
# White-background print-ready EQ screenshot from any preset or custom 7-band gains
python3 tools/render_eq.py eq_vshape_light.png --preset vshape --theme light
python3 tools/render_eq.py eq_custom_light.png --gains "8,4,-3,-5,2,6,4" --theme light

# Or capture directly from a connected board over ST-LINK SWD
python3 ../common/dump_fb.py board_screenshot.png
```

## Measured Performance

Measured on **STM32F769NIH6 @ 216 MHz** (`I-Cache ON`, `D-Cache OFF`, `arm-none-eabi-gcc -mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard`, `app_eq.c`/`biquad_eq.c` compiled with `-O2`, `CMSISDSP` compiled with Release `-Os`) on true stereo **48 kHz** Line-In audio with `BLOCK_SIZE = 256` stereo frames (`5.33 ms`/block). At `fs = 48,000 Hz`, the real-time budget is **1,152,000 cycles/block** (`4,500.0 cycles/frame`).

| Preset | Cycles / 256 frames | Time / Block (us) | Cycles / Frame | 48 kHz CPU % |
| --- | ---: | ---: | ---: | ---: |
| `Flat (0 dB)` (initial) | 63,723 | 295.0 | 248.9 | 5.5% |
| `Bass Boost` | 63,794 | 295.3 | 249.2 | 5.5% |
| `Vocal Presence` | 63,717 | 295.0 | 248.9 | 5.5% |
| `V-Shape (Loudness)` | 63,786 | 295.3 | 249.2 | 5.5% |
| `Telephone (Lo-Fi)` | 63,738 | 295.1 | 249.0 | 5.5% |
| `Flat (0 dB)` (repeat) | 63,719 | 295.0 | 248.9 | 5.5% |
| `Bass Boost` (repeat) | 63,713 | 295.0 | 248.9 | 5.5% |

Key observations:

- **Constant O(1) runtime across presets**: All five presets stay tightly between `63,713` and `63,794` cycles/block (`<0.13%` variation), because the DSP always executes 14 fixed DF2T biquads (7 per channel) plus stereo 1-pole DC blocking and `int16`/`float` conversion regardless of gain settings.
- **Ample real-time headroom**: Even with `CMSISDSP` built at `-Os` (Release default), the full 48 kHz stereo 7-band equalizer uses only `5.5%` CPU (`~0.30 ms` out of `5.33 ms`).
- **Preset-switch overrun counter**: In the raw log below, `ovr` steps by `+1` on each full preset switch because synchronously redrawing all 7 sliders and the 720x148 composite frequency response curve into uncached SDRAM slightly exceeds one `5.33 ms` audio block; steady-state playback without full-screen preset redraws has zero overruns.

<details>
<summary>Raw serial output (<code>USART1 115200 8N1</code>)</summary>

```text
[EQ] ON  in=LINE v=60 cyc=63723 (5.5%) ovr=0 | 125:+0 250:+0 500:+0 1k:+0 2k:+0 4k:+0 8k:+0
[PRESET] Bass Boost
[EQ] ON  in=LINE v=60 cyc=63794 (5.5%) ovr=0 | 125:+9 250:+5 500:+1 1k:+0 2k:+0 4k:+0 8k:+0
[PRESET] Vocal Presence
[EQ] ON  in=LINE v=60 cyc=63717 (5.5%) ovr=1 | 125:-4 250:-2 500:+2 1k:+5 2k:+6 4k:+3 8k:-2
[PRESET] V-Shape (Loudness)
[EQ] ON  in=LINE v=60 cyc=63786 (5.5%) ovr=2 | 125:+7 250:+3 500:-3 1k:-4 2k:-2 4k:+4 8k:+7
[PRESET] Telephone (Lo-Fi)
[EQ] ON  in=LINE v=60 cyc=63738 (5.5%) ovr=3 | 125:-12 250:-6 500:+4 1k:+6 2k:+4 4k:-9 8k:-12
[PRESET] Flat (0 dB)
[EQ] ON  in=LINE v=60 cyc=63719 (5.5%) ovr=4 | 125:+0 250:+0 500:+0 1k:+0 2k:+0 4k:+0 8k:+0
[PRESET] Bass Boost
[EQ] ON  in=LINE v=60 cyc=63713 (5.5%) ovr=5 | 125:+9 250:+5 500:+1 1k:+0 2k:+0 4k:+0 8k:+0
```

</details>
