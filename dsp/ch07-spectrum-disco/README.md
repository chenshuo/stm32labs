# Chapter 7: Real-Time Windowed FFT Spectrum Analyzer on STM32F769I-DISCO

## Overview

This lab implements a real-time **48 kHz windowed audio spectrum analyzer & tuner** on the **STM32F769I-DISCO** board with an interactive **800×480 capacitive touchscreen UI**, covering Chapter 6 (`6.5` FFT) and Chapter 7 (`7.1` spectral leakage & windowing, `7.2` parabolic peak interpolation, `7.3` frequency resolution):

- **Selectable FFT Size**: `512` / `1024` / `2048` / `4096` (`arm_rfft_fast_f32`, $\Delta f = 93.8\text{ Hz} \dots 11.7\text{ Hz}$)
- **Selectable Window**: `RECT` (Rectangular) / `HANN` / `HAMM` (Hamming), coherent-gain normalized so a full-scale sine reads `0 dBFS`
- **Chapter 7.2 Parabolic Peak Interpolation**: refines the dominant peak frequency $f_0$ to sub-bin precision, displays the nearest 12-TET musical note & cent offset (`A4 +02c`), and estimates THD from harmonics 2–5 (an ideal square wave therefore reads about 38.9%, not the full 48.3%)
- **Update rate**: audio arrives in 512-sample blocks (10.67 ms) into a 4096-sample ring buffer; the main loop recomputes and redraws the spectrum about 18 times per second
- **800×480 LCD + Touch UI**: live dBFS spectrum (`0` to `-100 dBFS`), toggleable **Linear (`0–12 kHz`) / Log (`20 Hz–20 kHz`)** frequency axis, **Peak Hold** envelope, **Freeze** display, and live Cortex-M7 `DWT->CYCCNT` FFT cycle readout

## Hardware

- **Board**: STMicroelectronics **STM32F769I-DISCO** (STM32F769NIH6, Cortex-M7 @ 216 MHz)
- **Display & Touch**: 4-inch **800×480 MIPI-DSI LCD** + **FT6x06 capacitive touchscreen**
- **Audio Input** (auto-switching):
  - **Onboard stereo PDM MEMS microphones** via `DFSDM1` (`48 kHz`)
  - **3.5 mm Line-In jack** (`CN6`) via WM8994 ADC → `SAI1_Block_B`
- **Audio Output**: **3.5 mm headphone jack** (`CN7`) monitor pass-through (toggleable via `m` or blue `USER` button)
- **Serial Console**: **USART1** via ST-LINK Virtual COM Port (`115200 8N1`)

## Build & Flash

```bash
cmake --preset Release
cmake --build --preset Release
STM32_Programmer_CLI -c port=SWD -w build/Release/ch07-spectrum-disco.elf -v -rst
```

## Controls (Touchscreen & Serial `115200 8N1`)

Touch the bottom bar buttons (`N`, `WIN`, `LIN/LOG`, `PK:ON/OFF`, `FREEZE`, `INPUT`) or send single-key commands over UART:

| Key | Action |
| --- | --- |
| `n` | Cycle FFT size (`512` → `1024` → `2048` → `4096`) |
| `w` | Cycle window (`RECT` → `HANN` → `HAMM`) |
| `x` | Toggle frequency axis (`Linear 0–12 kHz` / `Log 20 Hz–20 kHz`) |
| `k` | Cycle Peak envelope (`DECAY` ~18 dB/s → `HOLD` → `OFF`, clears peak) |
| `f` | Freeze / resume display |
| `t` | Toggle color theme (`DARK` / white print-ready `LIGHT`; also tap top bar) |
| `r` | Run Cortex-M7 DWT benchmark for `N = 512, 1024, 2048, 4096` |
| `m` | Toggle headphone monitor (also blue `USER` button) |
| `i` | Cycle input source (`Auto` → `PDM Mic` → `Line-In`) |
| `+` / `-` | Adjust headphone volume (`±5`) |
| `p` / `h` | Print status / help |

### Suggested Experiments

1. **Spectral Leakage (`w`)**: Feed a 1 kHz sine from `ch01-sinewave-nucleo` (or a phone tone generator) into Line-In, then tap `WIN:RECT` → `WIN:HANN` → `WIN:HAMM` to watch the sidelobe floor drop by >30 dB.
2. **Resolution vs. Speed (`n` and `r`)**: Cycle `N = 512 .. 4096` and press `r` over UART to compare $\Delta f = f_s / N$ against `arm_rfft_fast_f32` cycle counts.
3. **Peak Interpolation Tuner**: Whistle or play a pure tone and verify that $f_0$ tracks smoothly between integer FFT bins (`df = 46.9 Hz` at `N = 1024`).

## Pixel-Exact Screenshots (No Camera Needed)

### 1. Offline Host Renderer (`tools/render_wav.py`) — Feed Any `.wav` / `.flac` / Synthetic Tone

Compiles the **exact same** `Core/Src/fft_analyzer.c`, `Core/Src/fft_ui.c`, shared `../common/{fb_draw.h,host_rfft.h}`, and ST `sFONT` tables natively on Linux/macOS (`-DHOST_SIM`) to render pixel-exact 800×480 PNG screenshots:

```bash
# White-background print-ready screenshot from an audio clip
python3 tools/render_wav.py input.wav out_light.png --theme light --fft 2048 --start 0.3 --duration 1.2 --peak hold

# Compare Rectangular vs. Hann window leakage on a synthetic 440 Hz tone
python3 tools/render_wav.py synth:440 out_rect.png --theme light --win rect --fft 1024
python3 tools/render_wav.py synth:440 out_hann.png --theme light --win hann --fft 1024

# Square-wave harmonic spectrum + THD readout on Log axis
python3 tools/render_wav.py synth:square:440 out_sq.png --theme light --fft 2048 --scale log --peak off
```

### 2. Live Board SWD Framebuffer Capture (`../common/dump_fb.py`)

```bash
python3 ../common/dump_fb.py board_screenshot.png
```
