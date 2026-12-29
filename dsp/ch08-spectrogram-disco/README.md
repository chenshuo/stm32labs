# Chapter 8: Real-Time STFT Spectrogram Waterfall & Spectral-Subtraction Denoiser (STM32F769I-DISCO)

Real-time Short-Time Fourier Transform (STFT) hardware lab on **STM32F769I-DISCO** (Cortex-M7 @ 216 MHz + 800x480 MIPI-DSI LCD + FT6x06 capacitive touch + WM8994 audio codec + CMSIS-DSP).

## Features

- **8A - Real-Time Color Spectrogram Waterfall**:
  - Sample rate `fs = 22,050 Hz` (`11.025 kHz` Nyquist), sliding `2048`-sample ring buffer, Hann window, selectable STFT window size **`N = 256 / 512 / 1024 / 2048`** (default **`N = 1024`**, `46.4 ms`, `df = 21.5 Hz`, `75%` overlap at `hop = 256`) to observe the **time-frequency resolution trade-off** live.
  - **Linear** (`0-11 kHz`) and **Logarithmic** (`60 Hz-11 kHz`) frequency axes.
  - Hardware-accelerated non-blocking horizontal waterfall scrolling via **DMA2D** Mem2Mem (using an off-screen SDRAM scratch region at `0xC0200000` for overlap-safe blits): renders **`1 px` per every 256-sample hop** (`11.61 ms/col`, `688 px = 8.0 s`) into an **8-column SRAM FIFO** (`10.6 KB`, ~93 ms buffer), and triggers one 2-pass DMA2D scroll per **4 columns** (`4 px` / `46.4 ms` = `21.5 fps` vs `~25.9 ms` DMA2D, leaving ~44% DMA2D headroom and zero dropped columns).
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
| `N:1024` | Cycle STFT window size `256 -> 512 -> 1024 -> 2048` (default `1024`) |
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
| 256 | 86.1 | OFF | - | 18,129 | 41,452 | 63,905 | 2.5% |
| 512 | 43.1 | OFF | - | 38,498 | 82,424 | 125,518 | 5.0% |
| 1024 | 21.5 | OFF | - | 72,258 | 127,763 | 205,161 | 8.2% |
| 2048 | 10.8 | OFF | - | 167,760 | 144,114 | 318,102 | 12.7% |
| 512 | 43.1 | ON | 99,548 | 38,413 | 82,360 | 222,223 | 8.9% |
| 1024 | 21.5 | ON | 99,560 | 72,222 | 142,436 | 316,664 | 12.6% |
| 2048 | 10.8 | ON | 99,553 | 167,759 | 328,399 | 599,277 | 23.9% |

| Display / DMA2D Operation | Measured Time |
| --- | --- |
| DMA2D 2-pass batch scroll (`684x340` ARGB8888, 4 cols = `46.4 ms` budget) | `5,602,171 cyc` (`25.94 ms`) |
| Column CPU render (`N = 1024`, `340 px`, Linear) | `51,690 cyc` (`239.3 us`) |
| Column CPU render (`N = 1024`, `340 px`, Log) | `52,209 cyc` (`241.7 us`) |

Key observations:

- **Zero audio overruns and zero dropped spectrogram columns with batched non-blocking DMA2D**: Each 2-pass ARGB8888 scroll (~3.72 MB SDRAM traffic) takes `25.94 ms` on DMA2D hardware. Running it synchronously previously caused audio `ovr` to climb past `4,458`; scrolling every 2 hops (`23.22 ms`) still outpaced DMA2D (`~25.9 ms`) and dropped ~11% of columns. Pushing every hop (`1 px/hop`) into an 8-column SRAM FIFO and batching 4 columns per DMA2D scroll (`684x340`, `46.44 ms` budget = `21.5 fps`) leaves ~44% DMA2D headroom and keeps `drop=0` and `ovr=0` across >9,000 continuous live columns (`col=9027 drop=0 ovr=0`).
- **Constant 8B denoiser cost**: The 512-pt 50%-overlap sqrt-Hann WOLA spectral-subtraction denoiser takes a steady `~99,550 cycles/hop` (`0.46 ms`, `4.0%` CPU). Even the heaviest configuration (`N = 2048` + `dn=ON`) uses only `23.9%` CPU (`12.6%` at `N = 1024` + `dn=ON`).
- **`log10f()` dominates at large `N`**: Converting power bins to dBFS (~320 cycles/bin without D-Cache) reaches `328,399 cycles` at `N = 2048 dn=ON`. In the boot benchmark, `N = 1024/2048 dn=OFF` show lower `mag` because the 256-sample repeating prime leaves some bins below `-100 dB` (skipping `log10f()`). Under live audio input, quiet bins skip `log10f()` too, so `N = 1024 dn=OFF` runs around `5.1%–9.3%` CPU (`mag = 50k–155k` cycles).

<details>
<summary>Raw serial output (<code>USART1 115200 8N1</code>)</summary>

```text
=== STM32F769I-DISCO Chapter 8: STFT Spectrogram & Denoiser ===
fs=22050 Hz, hop=256 (11.61 ms), 8A DMA2D waterfall + 8B spectral subtraction

=== Chapter 8 STFT + Denoiser + DMA2D Benchmark (@ 216 MHz, -O2, DTCM) ===
fs=22050 Hz, hop=256 (11.61 ms = 2507755 cyc/hop budget)
  N= 256 (df=86.1 Hz) dn=OFF : stft= 18129 mag= 41452 hop= 63905 ( 2.5%)
  N= 512 (df=43.1 Hz) dn=OFF : stft= 38498 mag= 82424 hop=125518 ( 5.0%)
  N=1024 (df=21.5 Hz) dn=OFF : stft= 72258 mag=127763 hop=205161 ( 8.2%)
  N=2048 (df=10.8 Hz) dn=OFF : stft=167760 mag=144114 hop=318102 (12.7%)
  N= 512 (df=43.1 Hz) dn=ON  : dn= 99548 stft= 38413 mag= 82360 hop=222223 ( 8.9%)
  N=1024 (df=21.5 Hz) dn=ON  : dn= 99560 stft= 72222 mag=142436 hop=316664 (12.6%)
  N=2048 (df=10.8 Hz) dn=ON  : dn= 99553 stft=167759 mag=328399 hop=599277 (23.9%)
  DMA2D 2-pass batch scroll (684x340, 4 cols = 46.4ms) : 5602171 cyc (25.94 ms)
  Column CPU render (N=1024, 340 px)      : LIN=51690 cyc (239.3 us), LOG=52209 cyc (241.7 us)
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

[INPUT] mode=PDM Mic
[INPUT] mode=Line-In (3.5 mm)
[INPUT] active=Line-In (Line-In (3.5 mm))
[SPEC] N=1024 LIN DARK dn=OFF in=LINE stft=72251 mag=52787 dn_cyc=0 hop=130215 (5.2%) dma2d=25.90ms/4col col=871 drop=0 ovr=0
[SPEC] N=1024 LIN LIGHT dn=OFF in=LINE stft=72286 mag=55729 dn_cyc=0 hop=133245 (5.3%) dma2d=26.49ms/4col col=1002 drop=0 ovr=0
[SPEC] N=1024 LIN LIGHT dn=OFF in=LINE stft=72208 mag=50914 dn_cyc=0 hop=128338 (5.1%) dma2d=26.48ms/4col col=1337 drop=0 ovr=0
[SPEC] N=1024 LIN LIGHT dn=OFF in=LINE stft=72264 mag=50605 dn_cyc=0 hop=128057 (5.1%) dma2d=26.49ms/4col col=3761 drop=0 ovr=0
[SPEC] N=1024 LIN LIGHT dn=OFF in=LINE stft=72228 mag=115601 dn_cyc=0 hop=192990 (7.7%) dma2d=26.11ms/4col col=5216 drop=0 ovr=0
[SPEC] N=1024 LOG LIGHT dn=OFF in=LINE stft=72255 mag=154834 dn_cyc=0 hop=232251 (9.3%) dma2d=25.90ms/4col col=6079 drop=0 ovr=0
[SPEC] N=1024 LOG LIGHT dn=OFF in=LINE stft=72205 mag=89938 dn_cyc=0 hop=167319 (6.7%) dma2d=25.90ms/4col col=6837 drop=0 ovr=0
[SPEC] N=1024 LOG LIGHT dn=OFF in=LINE stft=72236 mag=115793 dn_cyc=0 hop=193191 (7.7%) dma2d=26.49ms/4col col=8000 drop=0 ovr=0
[SPEC] N=1024 LOG LIGHT dn=OFF in=LINE stft=72294 mag=118193 dn_cyc=0 hop=195649 (7.8%) dma2d=26.31ms/4col col=9027 drop=0 ovr=0
```

</details>

## Live Board Screenshot

Captured directly from the STM32F769I-DISCO SDRAM framebuffer over ST-LINK SWD (`python3 ../common/dump_fb.py`) with spoken Chinese poetry (*Chunxiao*) fed through Line-In (`Hann N = 1024`, `46.4 ms`, `df = 21.5 Hz`, `Scale: Log`, full `-8.0s .. 0.0s` waterfall with zero dropped columns):

![Live STM32F769I-DISCO STFT spectrogram waterfall of spoken poetry](ch08-spec-poem-lcd.png)

## Pixel-Exact Screenshots (No Camera Needed)

Two tools in `tools/` generate lossless 800x480 PNG screenshots without photographing the LCD:

### 1. Offline Host Renderer (`tools/render_wav.py`) - Feed Any `.wav` / `.flac` / `.mp3`

Compiles the **exact same** `Core/Src/spec_engine.c`, `Core/Src/spec_ui.c`, and `bsp/Fonts/font{12,16,20}.c` natively on Linux/macOS (`-DHOST_SIM`) into `/tmp/ch08_sim_host` and renders the identical 800x480 framebuffer to PNG:

```bash
# White-background print-ready screenshot (default N=1024, Linear)
python3 tools/render_wav.py input.wav out_light.png --theme light --fft 1024

# White-background Log-frequency screenshot (N=1024)
python3 tools/render_wav.py input.flac out_log.png --theme light --fft 1024 --scale log

# Dark-theme screenshot
python3 tools/render_wav.py input.wav out_dark.png --theme dark --fft 1024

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
