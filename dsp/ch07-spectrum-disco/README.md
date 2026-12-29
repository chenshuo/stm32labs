# Chapter 7: Real-Time Windowed FFT Spectrum Analyzer on STM32F769I-DISCO

## Overview

This lab implements a real-time **48 kHz windowed audio spectrum analyzer & tuner** on the **STM32F769I-DISCO** board with an interactive **800x480 capacitive touchscreen UI**, covering Chapter 6 (`6.5` FFT) and Chapter 7 (`7.1` spectral leakage & windowing, `7.2` parabolic peak interpolation, `7.3` frequency resolution):

- **Selectable FFT Size**: `512` / `1024` / `2048` / `4096` (`arm_rfft_fast_f32`, $\Delta f = 93.8\text{ Hz} \dots 11.7\text{ Hz}$)
- **Selectable Window**: `RECT` (Rectangular) / `HANN` / `HAMM` (Hamming), coherent-gain normalized so a full-scale sine reads `0 dBFS`
- **Chapter 7.2 Parabolic Peak Interpolation**: refines the dominant peak frequency $f_0$ to sub-bin precision, displays the nearest 12-TET musical note & cent offset (`A4 +02c`), and estimates THD from harmonics 2-5 (an ideal square wave therefore reads about 38.9%, not the full 48.3%)
- **Update rate**: audio arrives in 512-sample blocks (10.67 ms) into a 4096-sample ring buffer; the main loop recomputes and redraws the spectrum about 18 times per second
- **800x480 LCD + Touch UI**: live dBFS spectrum (`0` to `-100 dBFS`), toggleable **Linear (`0-12 kHz`) / Log (`20 Hz-20 kHz`)** frequency axis, **Peak Hold** envelope, **Freeze** display, and live Cortex-M7 `DWT->CYCCNT` FFT cycle readout

## Hardware

- **Board**: STMicroelectronics **STM32F769I-DISCO** (STM32F769NIH6, Cortex-M7 @ 216 MHz)
- **Display & Touch**: 4-inch **800x480 MIPI-DSI LCD** + **FT6x06 capacitive touchscreen**
- **Audio Input** (auto-switching):
  - **Onboard stereo PDM MEMS microphones** via `DFSDM1` (`48 kHz`)
  - **3.5 mm Line-In jack** (`CN6`) via WM8994 ADC -> `SAI1_Block_B`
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
| `n` | Cycle FFT size (`512` -> `1024` -> `2048` -> `4096`) |
| `w` | Cycle window (`RECT` -> `HANN` -> `HAMM`) |
| `x` | Toggle frequency axis (`Linear 0-12 kHz` / `Log 20 Hz-20 kHz`) |
| `k` | Cycle Peak envelope (`DECAY` ~18 dB/s -> `HOLD` -> `OFF`, clears peak) |
| `f` | Freeze / resume display |
| `t` | Toggle color theme (`DARK` / white print-ready `LIGHT`; also tap top bar) |
| `r` | Run Cortex-M7 DWT benchmark for `N = 512, 1024, 2048, 4096` |
| `m` | Toggle headphone monitor (also blue `USER` button) |
| `i` | Cycle input source (`Auto` -> `PDM Mic` -> `Line-In`) |
| `+` / `-` | Adjust headphone volume (`+/-5`) |
| `p` / `h` | Print status / help |

### Suggested Experiments

1. **Spectral Leakage (`w`)**: Feed a 1 kHz sine from `ch01-sinewave-nucleo` (or a phone tone generator) into Line-In, then tap `WIN:RECT` -> `WIN:HANN` -> `WIN:HAMM` to watch the sidelobe floor drop by >30 dB.
2. **Resolution vs. Speed (`n` and `r`)**: Cycle `N = 512 .. 4096` and press `r` over UART to compare $\Delta f = f_s / N$ against `arm_rfft_fast_f32` cycle counts.
3. **Peak Interpolation Tuner**: Whistle or play a pure tone and verify that $f_0$ tracks smoothly between integer FFT bins (`df = 46.9 Hz` at `N = 1024`).

## Measured Performance

Measured on **STM32F769NIH6 @ 216 MHz** (`I-Cache ON`, `D-Cache OFF`, `arm-none-eabi-gcc -mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard`, `Core/Src/*.c` and `CMSISDSP` compiled with `-O2`, FFT buffers in zero-wait-state DTCM-RAM, `fs = 48,000 Hz`). Standalone `arm_rfft_fast_f32` cycles are measured at boot with interrupts disabled via `DWT->CYCCNT`.

| FFT Size (`N`) | df (Hz) | Frame (ms) | `arm_rfft_fast_f32` (cyc) | Time (us) | Cycles / pt | Live `win + rfft` (cyc) |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 512 | 93.8 | 10.67 | 36,484 | 168.9 | 71.3 | - |
| 1024 | 46.9 | 21.33 | 67,988 | 314.8 | 66.4 | 72,466 |
| 2048 | 23.4 | 42.67 | 159,397 | 737.9 | 77.8 | 168,247 |
| 4096 | 11.7 | 85.33 | 336,926 | 1559.8 | 82.3 | - |

Key observations:

- **Ample real-time headroom**: Even at `N = 4096`, one real FFT takes `1.56 ms` (`< 2%` of the `85.33 ms` frame duration), which is `< 3%` CPU at the ~18 Hz UI refresh rate.
- **Windowing overhead**: Subtracting the standalone benchmark from the live `[FFT]` readout gives a steady `arm_mult_f32` Hann window cost of `4.3-4.4` cycles/pt (`+4,478` cyc at `N = 1024`, `+8,850` cyc at `N = 2048`).
- **`N = 1024` radix-8 sweet spot**: `arm_rfft_fast_f32(N)` delegates to an `N/2`-point complex FFT; `N = 1024` maps to a pure radix-8 `512 = 8^3` transform (`66.4` cyc/pt), whereas `N = 512` uses mixed radix-8/4 (`71.3` cyc/pt) and `2048`/`4096` add an extra radix-2/radix-4 stage.
- **Oboe A4 Line-In test**: Playing the Oboe A4 (`440 Hz`) steady-state clip into Line-In locks the peak detector onto the stronger 3rd harmonic around `1320 Hz` (`E6`, within `-5c` to `+4c` of `1318.5 Hz`).
- **Overrun counter note**: The raw log below was captured before replacing the CPU plot-area clear with DMA2D hardware fills (`BSP_LCD_FillRect`), removing per-column `powf()` calls on the log axis, and splitting FFT compute and LCD redraw across separate post-audio-block windows to eliminate UI-induced `ovr`.

<details>
<summary>Raw serial output (<code>USART1 115200 8N1</code>)</summary>

```text
=== STM32F769I-DISCO Chapter 7: Real-Time FFT Spectrum Analyzer ===
fs=48000 Hz, B=512 (10.67 ms), N=512..4096, Rect/Hann/Hamming + Ch7.2 Peak Fit

=== Chapter 7 CMSIS-DSP arm_rfft_fast_f32 Benchmark (@ 216 MHz, -O2, DTCM) ===
  N= 512 (df= 93.8 Hz) :  36484 cyc ( 168.9 us)
  N=1024 (df= 46.9 Hz) :  67988 cyc ( 314.8 us)
  N=2048 (df= 23.4 Hz) : 159397 cyc ( 737.9 us)
  N=4096 (df= 11.7 Hz) : 336926 cyc (1559.8 us)
===================================================================

Controls (USART1 115200 8N1, touchscreen, or blue USER button):
  n   : cycle FFT size (512 / 1024 / 2048 / 4096)
  w   : cycle window (RECT / HANN / HAMM)
  x   : toggle frequency axis (Linear 0-12kHz / Log 20Hz-20kHz)
  k   : cycle peak envelope (DECAY ~18dB/s / HOLD / OFF)
  f   : freeze / resume spectrum display
  t   : toggle color theme (DARK / white print-ready LIGHT; also tap top bar)
  r   : run DWT cycle benchmark for N=512..4096
  m   : toggle headphone monitor (also blue USER button)
  i   : cycle input source (Auto / Mic / Line-In)
  +/- : headphone volume +/- 5 (current: 60)
  p   : print current FFT status
  h   : show this help

[INPUT] active=Line-In (Line-In (3.5 mm))
[FFT] N=1024 win=HANN LIN in=LINE mon=ON f0=0.0Hz (-- +0c) pk=-83.4dB cyc=73520 ovr=9
[FFT] N=1024 win=HANN LIN in=LINE mon=ON f0=1318.7Hz (E6 +0c) pk=-27.7dB cyc=72466 ovr=11
[FFT] N=1024 win=HANN LIN in=LINE mon=ON f0=1320.6Hz (E6 +3c) pk=-27.5dB cyc=72489 ovr=12
[FFT] N=1024 win=HANN LIN in=LINE mon=ON f0=0.0Hz (-- +0c) pk=-73.2dB cyc=72460 ovr=14
[FFT] N=1024 win=HANN LIN in=LINE mon=ON f0=1315.0Hz (E6 -5c) pk=-27.9dB cyc=72508 ovr=15
[FFT] N=1024 win=HANN LIN in=LINE mon=ON f0=1321.0Hz (E6 +3c) pk=-27.5dB cyc=72497 ovr=16
[FFT] N=1024 win=HANN LIN in=LINE mon=ON f0=1320.7Hz (E6 +3c) pk=-27.7dB cyc=72544 ovr=21
[FFT] N=2048 win=HANN LIN in=LINE mon=ON f0=1321.3Hz (E6 +4c) pk=-28.1dB cyc=168247 ovr=142
[FFT] N=2048 win=HANN LIN in=LINE mon=ON f0=1318.7Hz (E6 +0c) pk=-27.7dB cyc=168252 ovr=143
[FFT] N=2048 win=HANN LIN in=LINE mon=ON f0=1319.3Hz (E6 +1c) pk=-28.6dB cyc=168252 ovr=149
```

</details>

## Live Board Screenshot

Captured directly from the STM32F769I-DISCO SDRAM framebuffer over ST-LINK SWD (`python3 ../common/dump_fb.py`) with Oboe A4 (`440 Hz`) played into Line-In (`N = 2048`, `HANN`, `LIN 12k`, `df = 23.4 Hz`), locking onto the strongest 3rd harmonic at `f0 = 1320.5 Hz (E6 +3c, -28.0 dBFS)` with `THD = 9.4%` (`169,373` FFT cycles):

![Live STM32F769I-DISCO 2048-pt Hann FFT spectrum of Oboe A4](ch07-fft-oboe-lcd.png)

## Pixel-Exact Screenshots (No Camera Needed)

### 1. Offline Host Renderer (`tools/render_wav.py`) - Feed Any `.wav` / `.flac` / Synthetic Tone

Compiles the **exact same** `Core/Src/fft_analyzer.c`, `Core/Src/fft_ui.c`, shared `../common/{fb_draw.h,host_rfft.h}`, and ST `sFONT` tables natively on Linux/macOS (`-DHOST_SIM`) to render pixel-exact 800x480 PNG screenshots:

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

