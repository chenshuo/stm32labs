# Chapter 10: Real-Time Pitch Shifting, YIN & Auto-Tune on STM32F769I-DISCO

Real-time **32 kHz** time-domain pitch shifter, **YIN pitch detector**, and **chromatic Auto-Tune** lab on **STM32F769I-DISCO** (Cortex-M7 @ 216 MHz + 800×480 MIPI-DSI LCD + FT6x06 capacitive touch + WM8994 audio codec), covering Chapter 10 (`§10.2` OLA/WSOLA, `§10.4` real-time pitch shifting, `§10.5` YIN CMNDF & Auto-Tune).

## Features

- **Real-Time Dual-Read-Pointer Pitch Shifter (`pitch_engine.c`)**:
  - Sample rate `fs = 32,000 Hz` (`BLOCK_SIZE = 256`, `8.00 ms` per block), 4096-sample circular delay line, 4-point Catmull-Rom cubic fractional interpolation, constant-gain `sin²/cos²` Hann crossfade (`W = 1024` samples = `32 ms`).
  - Toggleable **WSOLA phase alignment** (normalized cross-correlation at every head wrap, `±240` samples = `±7.5 ms`) vs. **naive Fairbanks OLA** (`δ = 0`) so you can hear the splice artifacts disappear in real time.
  - Four modes:
    - **`BYPASS`**: Dry pass-through (YIN pitch tracking remains live).
    - **`SHIFT`**: Constant manual shift from **`-12` to `+12` semitones** in 1-semitone steps (preserving speed & duration).
    - **`ATUNE`**: Live chromatic **Auto-Tune** — tracks $f_0(t)$ via YIN and continuously pulls pitch onto the nearest 12-TET semitone (`Δs = round(m) - m`).
    - **`HARM`**: 50% dry + 50% pitch-shifted harmony mix.
- **Real-Time YIN Pitch Detector (`§9.5`)**:
  - 2× decimated (`16 kHz`, `W = 256`, `τ ∈ [13, 200]` → `80–1230 Hz`) difference function $d(\tau)$ and CMNDF $d'(\tau)$ with `0.15` threshold + 3-point parabolic lag interpolation.
- **800×480 Touchscreen UI (`pitch_ui.c`, shared `dsp/common/fb_draw.h`)**:
  - **Left panel**: Live scrolling pitch trajectory $f_0(t)$ (`~3.8 s`, dashed amber = raw input, solid blue/cyan = shifted/auto-tuned output) on a 2-octave 12-TET semitone grid.
  - **Right panel**: Live YIN CMNDF curve $d'(\tau)$ with dashed `0.15` threshold and highlighted valley $\tau^*$.
  - Dual **DARK** and white print-ready **LIGHT** themes.
- **Audio Input Auto-Switching**:
  - Automatically switches between **3.5 mm Line-In (`CN11`)** and **onboard stereo PDM microphones** (`DFSDM1`), with WM8994 headphone monitoring on **3.5 mm Line-Out (`CN12`)** (default volume `60`).

## Controls

### Touchscreen (Bottom Bar)

| Button | Action |
| --- | --- |
| `BYPASS` / `SHIFT` / `ATUNE` / `HARM` | Cycle operating mode (also mapped to blue **USER** button) |
| `SEMI -` / `SEMI +` | Decrease / increase manual shift by 1 semitone (`-12 .. +12`) |
| `WSOLA` / `OLA` | Toggle WSOLA waveform-similarity alignment vs. naive Fairbanks OLA |
| `FREEZE` / `RESUME` | Freeze or resume LCD plots |
| `DARK` / `LIGHT` | Toggle dark LCD theme / white print-ready theme |

### Serial Console (`USART1` 115200 8N1)

| Key | Action |
| --- | --- |
| `0`–`3` | Select mode (`0`=Bypass, `1`=Shift, `2`=Auto-Tune, `3`=Harmony) |
| `[` / `]` | Manual shift `-1` / `+1` semitone |
| `w` | Toggle `WSOLA` vs. `OLA` |
| `f` | Freeze / resume display |
| `t` | Toggle `DARK` / `LIGHT` theme |
| `m` | Mute / unmute headphone output |
| `i` | Cycle input source (`Auto` → `PDM Mic` → `Line-In`) |
| `+` / `-` | Adjust headphone volume (`±5`) |
| `p` / `h` | Print live pitch & CPU status / help |

## Build & Flash

```bash
cmake --preset Release
cmake --build build/Release
STM32_Programmer_CLI -c port=SWD -w build/Release/ch10-pitch-disco.elf -v -rst
```

## Pixel-Exact Screenshots & Offline Audio Test (No Camera Needed)

### 1. Offline Host Renderer (`tools/render_wav.py`)

Compiles the **exact same** `Core/Src/pitch_engine.c`, `Core/Src/pitch_ui.c`, shared `../common/fb_draw.h`, and ST `sFONT` bitmaps natively on Linux/macOS (`-DHOST_SIM`), producing both an 800×480 PNG screenshot and an optional 32 kHz processed `.wav` file:

```bash
# Reproduce Chapter 10.5.2 out-of-tune 4-note melody (C4, D4+45c, E4-40c, C4) -> Auto-Tune
python3 tools/render_wav.py synth:autotune ch09_atune_light.png --theme light --mode autotune --out-wav atune.wav

# Shift real speech/music up +5 semitones with WSOLA
python3 tools/render_wav.py input.wav ch09_shift.png --theme light --mode shift --semi 5 --out-wav shifted.wav

# Compare naive Fairbanks OLA vs. WSOLA
python3 tools/render_wav.py synth:440 ch09_ola.png --theme light --mode shift --semi 7 --ola --out-wav tone_ola.wav
```

### 2. Live Board SWD Framebuffer Capture (`../common/dump_fb.py`)

```bash
python3 ../common/dump_fb.py board_screenshot.png
```
