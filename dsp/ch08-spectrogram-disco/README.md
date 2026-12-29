# Chapter 8: Real-Time STFT Spectrogram Waterfall & Spectral-Subtraction Denoiser (STM32F769I-DISCO)

Real-time Short-Time Fourier Transform (STFT) hardware lab on **STM32F769I-DISCO** (Cortex-M7 @ 216 MHz + 800x480 MIPI-DSI LCD + FT6x06 capacitive touch + WM8994 audio codec + CMSIS-DSP).

## Features

- **8A - Real-Time Color Spectrogram Waterfall**:
  - Sample rate `fs = 22,050 Hz` (`11.025 kHz` Nyquist), sliding `2048`-sample ring buffer, Hann window, selectable STFT window size **`N = 256 / 512 / 1024 / 2048`** (`11.6 ms` to `92.9 ms`, `df = 86.1 Hz` down to `10.8 Hz`) to observe the **time-frequency resolution trade-off** live.
  - **Linear** (`0-11 kHz`) and **Logarithmic** (`60 Hz-11 kHz`) frequency axes.
  - Hardware-accelerated non-blocking horizontal waterfall scrolling via **DMA2D** Mem2Mem (using an off-screen SDRAM scratch region at `0xC0200000` for overlap-safe blits), covering `~8.0 s` across 688 px (`2 px/column`).
  - Dual color themes: **DARK** (dark slate + Inferno LUT) and **LIGHT** (pure white print-ready background + White -> Ice-Blue -> Cobalt -> Violet -> Ink-Black LUT).
- **8B - Real-Time STFT Spectral-Subtraction Denoiser**:
  - 512-point, 50%-overlap (`hop = 256`, `11.6 ms`), sqrt-Hann WOLA (`STFT -> spectral subtraction -> ISTFT -> overlap-add`) running alongside the waterfall.
  - Press **NOISE** during ~0.23 s of background noise to capture the noise magnitude profile, then toggle **DN:ON** (touch button, blue USER button, or UART `d`) to hear the denoised output on headphones and see the background noise disappear on the spectrogram.
  - Each bin is scaled by `max(1 - 1.8 * |N[k]| / |X[k]|, 0.08)`, keeping its phase. The over-subtraction factor `1.8` and the floor `0.08` reduce musical noise. Only steady noise can be removed this way.
- **Audio Input Auto-Switching**:
  - Automatically switches between **3.5 mm Line-In (`CN6`)** and the **on-board PDM digital microphones** (overrideable via UART `i`).
  - Headphone monitoring on **3.5 mm headphone jack (`CN7`)** (default volume `60`).

## Controls

### Touchscreen (Bottom Bar)

| Button | Action |
|---|---|
| `N:512` | Cycle STFT window size `256 -> 512 -> 1024 -> 2048` |
| `LIN 11k` / `LOG 11k` | Toggle Linear / Logarithmic frequency axis |
| `DN:OFF` / `DN:ON` | Toggle 8B spectral-subtraction denoiser (auto-learns noise if not yet calibrated) |
| `NOISE` | Capture ~0.23 s (20 frames) of background noise profile |
| `FREEZE` / `RESUME` | Freeze or resume the waterfall display |
| `DARK` / `LIGHT` | Switch between dark LCD theme and white print-ready theme |

### Hardware Button & UART CLI (`115200 8N1` via ST-LINK VCP)

- **Blue USER button (`B1`)**: Toggle denoiser (`DN:ON` / `DN:OFF`).
- **UART keys**: `n` (cycle FFT size), `x` (Linear/Log), `d` (toggle denoiser), `c` (learn noise), `f` (freeze), `t` (dark/light theme), `i` (input auto/mic/line), `+`/`-` (volume), `m` (mute), `p` (status), `h` (help).

## Build & Flash

```bash
cmake --preset Release
cmake --build --preset Release
STM32_Programmer_CLI -c port=SWD -w build/Release/ch08-spectrogram-disco.elf -v -rst
```

## Measured Performance

Measured on **STM32F769NIH6 @ 216 MHz** (`I-Cache ON`, `D-Cache OFF`, `arm-none-eabi-gcc -mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard`, `Core/Src/*.c` and `CMSISDSP` compiled with `-O2`, DSP buffers in zero-wait-state DTCM-RAM, `fs = 22,050 Hz`, `hop = 256` samples = `11.61 ms` = `2,507,755 cycles/hop` budget). Boot benchmarks run automatically with interrupts disabled via `DWT->CYCCNT`.

| FFT Size (`N`) | df (Hz) | Denoiser | WOLA `dn` (cyc) | Win + FFT (cyc) | dB `mag` (cyc) | Hop Total (cyc) | CPU % |
| ---: | ---: | :---: | ---: | ---: | ---: | ---: | ---: |
| 256 | 86.1 | OFF | - | 18,394 | 40,023 | 62,753 | 2.5% |
| 512 | 43.1 | OFF | - | 38,891 | 79,749 | 123,236 | 4.9% |
| 1024 | 21.5 | OFF | - | 72,704 | 123,739 | 201,583 | 8.0% |
| 2048 | 10.8 | OFF | - | 169,587 | 140,090 | 315,917 | 12.6% |
| 512 | 43.1 | ON | 100,315 | 38,751 | 80,346 | 221,311 | 8.8% |
| 1024 | 21.5 | ON | 100,327 | 72,668 | 138,097 | 313,535 | 12.5% |
| 2048 | 10.8 | ON | 100,298 | 169,538 | 317,703 | 591,122 | 23.6% |

| Display / DMA2D Operation | Measured Time |
| --- | --- |
| DMA2D 2-pass scroll (`686x340` ARGB8888, async hardware) | `5,597,846 cyc` (`25.92 ms`) |
| Column CPU render (`N = 1024`, `340 px`, Linear) | `50,350 cyc` (`233.1 us`) |
| Column CPU render (`N = 1024`, `340 px`, Log) | `50,862 cyc` (`235.5 us`) |

Key observations:

- **Zero audio overruns with non-blocking DMA2D**: Each 2-pass `686x340` ARGB8888 scroll (~3.73 MB SDRAM traffic) takes `25.92 ms` on DMA2D hardware; polling it synchronously previously caused `ovr` to climb past `4,458`. Running the 2-pass scroll as a non-blocking state machine keeps `ovr=0` across all live modes.
- **Constant 8B denoiser cost**: The 512-pt 50%-overlap sqrt-Hann WOLA spectral-subtraction denoiser takes a steady `~100,315 cycles/hop` (`0.46 ms`, `4.0%` CPU). Even the heaviest configuration (`N = 2048` + `dn=ON`) uses only `23.6%` CPU (`12.5%` at `N = 1024` + `dn=ON`).
- **`log10f()` dominates at large `N`**: Converting power bins to dBFS (~310 cycles/bin without D-Cache) reaches `317,703 cycles` at `N = 2048 dn=ON`. In the boot benchmark, `N = 1024/2048 dn=OFF` show lower `mag` because the 256-sample repeating prime leaves some bins below `-100 dB` (skipping `log10f()`). Under live mic input, enabling `dn=ON` drops noise-floor bins below `-100 dB`, cutting `mag` from `140,094` to `27,559` cycles at `N = 1024`.

<details>
<summary>Raw serial output (<code>USART1 115200 8N1</code>)</summary>

```text
=== STM32F769I-DISCO Chapter 8: STFT Spectrogram & Denoiser ===
fs=22050 Hz, hop=256 (11.61 ms), 8A DMA2D waterfall + 8B spectral subtraction

=== Chapter 8 STFT + Denoiser + DMA2D Benchmark (@ 216 MHz, -O2, DTCM) ===
fs=22050 Hz, hop=256 (11.61 ms = 2507755 cyc/hop budget)
  N= 256 (df=86.1 Hz) dn=OFF : stft= 18394 mag= 40023 hop= 62753 ( 2.5%)
  N= 512 (df=43.1 Hz) dn=OFF : stft= 38891 mag= 79749 hop=123236 ( 4.9%)
  N=1024 (df=21.5 Hz) dn=OFF : stft= 72704 mag=123739 hop=201583 ( 8.0%)
  N=2048 (df=10.8 Hz) dn=OFF : stft=169587 mag=140090 hop=315917 (12.6%)
  N= 512 (df=43.1 Hz) dn=ON  : dn=100315 stft= 38751 mag= 80346 hop=221311 ( 8.8%)
  N=1024 (df=21.5 Hz) dn=ON  : dn=100327 stft= 72668 mag=138097 hop=313535 (12.5%)
  N=2048 (df=10.8 Hz) dn=ON  : dn=100298 stft=169538 mag=317703 hop=591122 (23.6%)
  DMA2D 2-pass scroll (686x340, async hw) : 5597846 cyc (25.92 ms)
  Column CPU render (N=1024, 340 px)      : LIN=50350 cyc (233.1 us), LOG=50862 cyc (235.5 us)
==========================================================================

Controls (USART1 115200 8N1, touchscreen, or blue USER button):
  n   : cycle STFT window size (256 / 512 / 1024 / 2048)
  x   : toggle Linear / Log frequency axis
  d   : toggle 8B STFT spectral subtraction denoiser (also USER button)
  c   : capture 0.23 s background noise profile for denoiser
  f   : freeze / resume waterfall (freeze before SWD framebuffer dump)
  t   : toggle Dark / Light (print-ready white) UI theme
  m   : toggle headphone monitor pass-through
  i   : cycle input source (Auto / Mic / Line-In)
  +/- : headphone volume +/- 5 (current: 60)
  p/h : print status / show help

[SPEC] N=512 LIN DARK dn=OFF in=MIC stft=39363 mag=75303 dn_cyc=0 hop=119340 (4.8%) dma2d=25.95ms col_cpu=45689 ovr=0
[DENOISE] Learning background noise (0.23 s)...
[SPEC] N=512 LIN DARK dn=ON in=MIC stft=39286 mag=72488 dn_cyc=0 hop=116393 (4.6%) dma2d=25.96ms col_cpu=45594 ovr=0
[SPEC] N=512 LIN DARK dn=ON in=MIC stft=38653 mag=32991 dn_cyc=100844 hop=174445 (7.0%) dma2d=26.54ms col_cpu=43352 ovr=0
[SPEC] N=1024 LIN DARK dn=ON in=MIC stft=38665 mag=19527 dn_cyc=100917 hop=161039 (6.4%) dma2d=26.54ms col_cpu=47008 ovr=0
[SPEC] N=1024 LIN DARK dn=ON in=MIC stft=72149 mag=27559 dn_cyc=100936 hop=203126 (8.1%) dma2d=26.66ms col_cpu=45812 ovr=0
[SPEC] N=1024 LIN DARK dn=OFF in=MIC stft=72223 mag=28313 dn_cyc=100911 hop=203929 (8.1%) dma2d=25.95ms col_cpu=45828 ovr=0
[SPEC] N=1024 LIN DARK dn=OFF in=MIC stft=72720 mag=140094 dn_cyc=0 hop=218020 (8.7%) dma2d=25.95ms col_cpu=47424 ovr=0
```

</details>

## Pixel-Exact Screenshots (No Camera Needed)

Two tools in `tools/` generate lossless 800x480 PNG screenshots without photographing the LCD:

### 1. Offline Host Renderer (`tools/render_wav.py`) - Feed Any `.wav` / `.flac` / `.mp3`

Compiles the **exact same** `Core/Src/spec_engine.c`, `Core/Src/spec_ui.c`, and `bsp/Fonts/font{12,16,20}.c` natively on Linux/macOS (`-DHOST_SIM`) into `/tmp/ch08_sim_host` and renders the identical 800x480 framebuffer to PNG:

```bash
# White-background print-ready screenshot (N=512, Linear)
python3 tools/render_wav.py input.wav out_light.png --theme light --fft 512

# White-background Log-frequency screenshot (N=1024)
python3 tools/render_wav.py input.flac out_log.png --theme light --fft 1024 --scale log

# Dark-theme screenshot
python3 tools/render_wav.py input.wav out_dark.png --theme dark --fft 512

# Simulate 8B denoiser (learn first 0.5 s as noise, then denoise) + export denoised WAV
python3 tools/render_wav.py noisy.wav out_dn.png --theme light --noise-sec 0.5 --denoise --out-wav clean.wav
```

### 2. Live Board SWD Framebuffer Capture (`../common/dump_fb.py`)

Reads the live 800x480 ARGB8888 LTDC framebuffer directly from SDRAM (`0xC0000000`, `1,536,000` bytes) over ST-LINK SWD - works with **all** STM32F769I-DISCO LCD labs (Ch4 EQ, Ch7 FFT, Ch8 Spectrogram):

```bash
# Capture directly from a connected board (press FREEZE first for a tear-free frame)
python3 ../common/dump_fb.py board_screenshot.png

# Or convert an existing GDB/OpenOCD raw memory dump:
#   (gdb) dump binary memory fb.bin 0xC0000000 0xC0177000
python3 ../common/dump_fb.py board_screenshot.png --from-bin fb.bin
```
