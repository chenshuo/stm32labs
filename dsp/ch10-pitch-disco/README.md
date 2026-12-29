# Chapter 10: Real-Time Pitch Shifting, YIN & Auto-Tune on STM32F769I-DISCO

Real-time **32 kHz** time-domain pitch shifter, **YIN pitch detector**, and **chromatic Auto-Tune** lab on **STM32F769I-DISCO** (Cortex-M7 @ 216 MHz + 800x480 MIPI-DSI LCD + FT6x06 capacitive touch + WM8994 audio codec), covering Chapter 10 (`Sec. 10.2` OLA/WSOLA, `Sec. 10.4` real-time pitch shifting, `Sec. 10.5` YIN CMNDF & Auto-Tune).

## Features

- **Real-Time Dual-Read-Pointer Pitch Shifter (`pitch_engine.c`)**:
  - Sample rate `fs = 32,000 Hz` (`BLOCK_SIZE = 256`, `8.00 ms` per block), 4096-sample circular delay line, 4-point Catmull-Rom cubic fractional interpolation, constant-gain `sin^2/cos^2` Hann crossfade (`W = 1024` samples = `32 ms`).
  - Toggleable **WSOLA phase alignment** (normalized cross-correlation at every head wrap, `+/-240` samples = `+/-7.5 ms`) vs. **naive Fairbanks OLA** (`delta = 0`) so you can hear the splice artifacts disappear in real time.
  - The read-head delay ranges over about `8 - 40 ms` (`264` to `1288` samples, before the WSOLA offset), on top of the DMA block buffering.
  - Pitch-ratio changes are smoothed with a time constant of about `12.5 ms` to avoid clicks.
  - Four modes:
    - **`BYPASS`**: Dry pass-through (YIN pitch tracking remains live).
    - **`SHIFT`**: Constant manual shift from **`-12` to `+12` semitones** in 1-semitone steps (preserving speed & duration).
    - **`ATUNE`**: Live chromatic **Auto-Tune** - tracks $f_0(t)$ via YIN and continuously pulls pitch onto the nearest 12-TET semitone (`Delta s = round(m) - m`).
    - **`HARM`**: 50% dry + 50% pitch-shifted harmony mix.
- **Real-Time YIN Pitch Detector (`Sec. 10.5`)**:
  - 2x decimated (`16 kHz`, `W = 256`, `tau in [13, 200]` -> `80-1230 Hz`) difference function $d(\tau)$ and CMNDF $d'(\tau)$ with `0.15` threshold + 3-point parabolic lag interpolation, updated every `16 ms`. Input below about `-42 dBFS` is treated as silence.
- **800x480 Touchscreen UI (`pitch_ui.c`, shared `dsp/common/fb_draw.h`)**:
  - **Left panel**: Live scrolling pitch trajectory $f_0(t)$ (`~3.8 s`, dashed amber = raw input, solid blue/cyan = shifted/auto-tuned output, computed as input pitch x current ratio rather than measured) on a 2-octave 12-TET semitone grid.
  - **Right panel**: Live YIN CMNDF curve $d'(\tau)$ with dashed `0.15` threshold and highlighted valley $\tau^*$.
  - Dual **DARK** and white print-ready **LIGHT** themes.
- **Audio Input Auto-Switching**:
  - Automatically switches between **3.5 mm Line-In (`CN6`)** and **onboard stereo PDM microphones** (`DFSDM1`), with WM8994 headphone monitoring on **3.5 mm Line-Out (`CN7`)** (default volume `60`).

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
| `0`-`3` | Select mode (`0`=Bypass, `1`=Shift, `2`=Auto-Tune, `3`=Harmony) |
| `[` / `]` | Manual shift `-1` / `+1` semitone |
| `w` | Toggle `WSOLA` vs. `OLA` |
| `f` | Freeze / resume display |
| `t` | Toggle `DARK` / `LIGHT` theme |
| `m` | Mute / unmute headphone output |
| `i` | Cycle input source (`Auto` -> `PDM Mic` -> `Line-In`) |
| `+` / `-` | Adjust headphone volume (`+/-5`) |
| `p` / `h` | Print live pitch & CPU status / help |

## Build & Flash

```bash
cmake --preset Release
cmake --build --preset Release
STM32_Programmer_CLI -c port=SWD -w build/Release/ch10-pitch-disco.elf -v -rst
```

## Measured Performance

Measured on **STM32F769NIH6 @ 216 MHz** (`I-Cache ON`, `D-Cache OFF`, `arm-none-eabi-gcc -mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard`, `Core/Src/*.c` and `CMSISDSP` compiled with `-O2`, DSP buffers in zero-wait-state DTCM-RAM, `fs = 32,000 Hz`, `BLOCK_SIZE = 256` = `8.00 ms` = `1,728,000 cycles/block` budget). Boot benchmarks run automatically over 16 consecutive blocks of a continuous 450 Hz multi-harmonic test tone with interrupts disabled via `DWT->CYCCNT`.

| Mode | Avg Cycles / Blk | Peak Cycles / Blk | Avg Time (us) | Avg CPU % |
| --- | ---: | ---: | ---: | ---: |
| `BYPASS (YIN only)` | 259,619 | 499,840 | 1201.9 | 15.0% |
| `SHIFT +7st (OLA)` | 354,253 | 601,814 | 1640.1 | 20.5% |
| `SHIFT +7st (WSOLA)` | 393,360 | 601,810 | 1821.1 | 22.8% |
| `AUTOTUNE (WSOLA+YIN)` | 357,366 | 597,814 | 1654.5 | 20.7% |
| `HARMONY +7st (WSOLA)` | 406,917 | 615,424 | 1883.9 | 23.5% |

Key observations:

- **YIN dominates the budget**: YIN runs every 2 blocks (`16 ms`) over 200 lags (`~500k` cycles / `2.31 ms` per call), so `BYPASS` peaks at nearly twice its average (`15.0%` avg CPU). When the input falls below the silence gate, YIN is skipped and live idle CPU drops to `6-9%`.
- **Low WSOLA overhead**: Adding dual-head cubic interpolation (`OLA`) costs `+5.5%` avg CPU, and enabling WSOLA cross-correlation alignment adds only `+2.3%` (`20.5%` -> `22.8%`).
- **Auto-Tune efficiency**: Because chromatic correction never shifts by more than `+/-0.5` semitone, head wraps are sparse and `AUTOTUNE` averages `20.7%` CPU (lower than constant `+7st`).
- **Ample headroom & zero overruns**: Even the heaviest `HARMONY` mode stays at `23.5%` avg CPU / `2.85 ms` peak (`35.6%` of the `8.00 ms` block budget), and live monitoring holds `ovr=0`.

<details>
<summary>Raw serial output (<code>USART1 115200 8N1</code>)</summary>

```text
=== STM32F769I-DISCO Chapter 10: Real-Time Pitch Shift & Auto-Tune ===
fs=32000 Hz, B=256 (8.00 ms), WSOLA/OLA Dual-Head + YIN Pitch Detector
PLEASE WEAR HEADPHONES (3.5 mm jack) or press 'm' to mute monitor!

=== Chapter 10 WSOLA + YIN Pitch Benchmark (@ 216 MHz, -O2, DTCM) ===
fs=32000 Hz, B=256 (8.00 ms = 1728000 cyc/blk), 16-blk avg/peak
  BYPASS (YIN only)    : avg=259619 peak=499840 (1201.9 us, 15.0%)
  SHIFT +7st (OLA)     : avg=354253 peak=601814 (1640.1 us, 20.5%)
  SHIFT +7st (WSOLA)   : avg=393360 peak=601810 (1821.1 us, 22.8%)
  AUTOTUNE (WSOLA+YIN) : avg=357366 peak=597814 (1654.5 us, 20.7%)
  HARMONY +7st (WSOLA) : avg=406917 peak=615424 (1883.9 us, 23.5%)
=====================================================================

Controls (USART1 115200 8N1, touchscreen, or blue USER button):
  0-3 : select mode (0=BYPASS, 1=SHIFT, 2=AUTOTUNE, 3=HARMONY; USER btn cycles)
  [/] : manual pitch shift -1 / +1 semitone (-12..+12, current: +4)
  w   : toggle WSOLA phase alignment vs naive Fairbanks OLA
  f   : freeze / resume LCD display
  t   : toggle color theme (DARK / white print-ready LIGHT)
  m   : mute / unmute headphone monitor
  i   : cycle input source (Auto / Mic / Line-In)
  +/- : headphone volume +/- 5 (current: 60)
  p   : print pitch & CPU status
  h   : show this help

[PITCH] mode=SHIFT semi=+4 WSOLA in=MIC f0=0.0Hz(--+0c)->-- cpu=6.7% pk=0% ovr=0
[INPUT] active=Line-In (Auto (Line-In > Mic))
[PITCH] mode=SHIFT semi=+4 WSOLA in=LINE f0=0.0Hz(--+0c)->-- cpu=8.1% pk=0% ovr=0
[PITCH] mode=SHIFT semi=+4 WSOLA in=LINE f0=0.0Hz(--+0c)->-- cpu=8.0% pk=1% ovr=0
[PITCH] mode=SHIFT semi=+4 WSOLA in=LINE f0=0.0Hz(--+0c)->-- cpu=6.3% pk=0% ovr=0
[INPUT] active=PDM Mic (Auto (Line-In > Mic))
[PITCH] mode=SHIFT semi=+4 WSOLA in=MIC f0=0.0Hz(--+0c)->-- cpu=8.6% pk=12% ovr=0
[PITCH] mode=SHIFT semi=+4 WSOLA in=MIC f0=0.0Hz(--+0c)->-- cpu=8.2% pk=0% ovr=0
[PITCH] mode=SHIFT semi=+4 WSOLA in=MIC f0=0.0Hz(--+0c)->-- cpu=8.5% pk=0% ovr=0
[PITCH] mode=SHIFT semi=+4 WSOLA in=MIC f0=0.0Hz(--+0c)->-- cpu=8.2% pk=0% ovr=0
[PITCH] mode=SHIFT semi=+4 WSOLA in=MIC f0=0.0Hz(--+0c)->-- cpu=7.3% pk=0% ovr=0
[PITCH] mode=SHIFT semi=+4 WSOLA in=MIC f0=0.0Hz(--+0c)->-- cpu=8.1% pk=0% ovr=0
[PITCH] mode=SHIFT semi=+4 WSOLA in=MIC f0=0.0Hz(--+0c)->-- cpu=8.5% pk=0% ovr=0
[PITCH] mode=SHIFT semi=+4 WSOLA in=MIC f0=0.0Hz(--+0c)->-- cpu=17.5% pk=0% ovr=0
```

</details>

## Live Board Screenshot

Captured directly from the STM32F769I-DISCO SDRAM framebuffer over ST-LINK SWD (`python3 ../common/dump_fb.py`) with a stepped melody played into Line-In (`SHIFT: +4st`, `WSOLA`, `IN: 495.6 Hz B4 +6c -> D#5`, `35.5% CPU`), showing the `3.8 s` input vs. shifted pitch trajectory (left) and the live YIN CMNDF curve `d'(tau)` locking at `tau = 32` (`496 Hz`, right):

![Live STM32F769I-DISCO WSOLA pitch shift and YIN CMNDF](ch10-pitch-shift-lcd.png)

## Pixel-Exact Screenshots & Offline Audio Test (No Camera Needed)

### 1. Offline Host Renderer (`tools/render_wav.py`)

Compiles the **exact same** `Core/Src/pitch_engine.c`, `Core/Src/pitch_ui.c`, shared `../common/fb_draw.h`, and ST `sFONT` bitmaps natively on Linux/macOS (`-DHOST_SIM`), producing both an 800x480 PNG screenshot and an optional 32 kHz processed `.wav` file:

```bash
# Reproduce Chapter 10.5.2 out-of-tune 4-note melody (C4, D4+45c, E4-40c, C4) -> Auto-Tune
python3 tools/render_wav.py synth:autotune ch10_atune_light.png --theme light --mode autotune --out-wav atune.wav

# Shift real speech/music up +5 semitones with WSOLA
python3 tools/render_wav.py input.wav ch10_shift.png --theme light --mode shift --semi 5 --out-wav shifted.wav

# Compare naive Fairbanks OLA vs. WSOLA (drop --ola for WSOLA). Use 470 Hz, not 440 Hz:
# the heads are 512 samples apart, almost exactly 7 cycles of 440 Hz, so OLA happens to stay aligned.
python3 tools/render_wav.py synth:470 ch10_ola.png --theme light --mode shift --semi 7 --ola --out-wav tone_ola.wav
```

Pitch measured from the exported WAV files: all four Auto-Tune notes land within 1 cent of C4, D4, E4, C4, and a 440 Hz tone shifted up 7 semitones reads 659.2 Hz (theory: 659.26 Hz).

### 2. Live Board SWD Framebuffer Capture (`../common/dump_fb.py`)

```bash
python3 ../common/dump_fb.py board_screenshot.png
```
