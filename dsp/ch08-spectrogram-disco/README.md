# Chapter 8: Real-Time STFT Spectrogram Waterfall & Spectral-Subtraction Denoiser (STM32F769I-DISCO)

Real-time Short-Time Fourier Transform (STFT) hardware lab on **STM32F769I-DISCO** (Cortex-M7 @ 216 MHz + 800×480 MIPI-DSI LCD + FT6x06 capacitive touch + WM8994 audio codec + CMSIS-DSP).

## Features

- **7A — Real-Time Color Spectrogram Waterfall**:
  - Sample rate `fs = 22,050 Hz` (`11.025 kHz` Nyquist), sliding `2048`-sample ring buffer, Hann window, selectable STFT window size **`N = 256 / 512 / 1024 / 2048`** (`11.6 ms` to `92.9 ms`, `df = 86.1 Hz` down to `10.8 Hz`) to observe the **time–frequency resolution trade-off** live.
  - **Linear** (`0–11 kHz`) and **Logarithmic** (`60 Hz–11 kHz`) frequency axes.
  - Hardware-accelerated horizontal waterfall scrolling via **DMA2D** Mem2Mem (using an off-screen SDRAM scratch region at `0xC0200000` for overlap-safe blits), covering `~8.0 s` across 688 px (`2 px/column` at `~43 fps`).
  - Dual color themes: **DARK** (dark slate + Inferno LUT) and **LIGHT** (pure white print-ready background + White → Ice-Blue → Cobalt → Violet → Ink-Black LUT).
- **7B — Real-Time STFT Spectral-Subtraction Denoiser**:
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
| `N:512` | Cycle STFT window size `256 → 512 → 1024 → 2048` |
| `LIN 11k` / `LOG 11k` | Toggle Linear / Logarithmic frequency axis |
| `DN:OFF` / `DN:ON` | Toggle 7B spectral-subtraction denoiser (auto-learns noise if not yet calibrated) |
| `NOISE` | Capture ~0.23 s (20 frames) of background noise profile |
| `FREEZE` / `RESUME` | Freeze or resume the waterfall display |
| `DARK` / `LIGHT` | Switch between dark LCD theme and white print-ready theme |

### Hardware Button & UART CLI (`115200 8N1` via ST-LINK VCP)

- **Blue USER button (`B1`)**: Toggle denoiser (`DN:ON` / `DN:OFF`).
- **UART keys**: `n` (cycle FFT size), `x` (Linear/Log), `d` (toggle denoiser), `c` (learn noise), `f` (freeze), `t` (dark/light theme), `i` (input auto/mic/line), `+`/`-` (volume), `m` (mute), `p` (status), `h` (help).

## Build & Flash

```bash
cmake --preset Release
cmake --build build/Release
STM32_Programmer_CLI -c port=SWD -w build/Release/ch08-spectrogram-disco.elf -v -rst
```

## Pixel-Exact Screenshots (No Camera Needed)

Two tools in `tools/` generate lossless 800×480 PNG screenshots without photographing the LCD:

### 1. Offline Host Renderer (`tools/render_wav.py`) — Feed Any `.wav` / `.flac` / `.mp3`

Compiles the **exact same** `Core/Src/spec_engine.c`, `Core/Src/spec_ui.c`, and `bsp/Fonts/font{12,16,20}.c` natively on Linux/macOS (`-DHOST_SIM`) into `/tmp/ch07_sim_host` and renders the identical 800×480 framebuffer to PNG:

```bash
# White-background print-ready screenshot (N=512, Linear)
python3 tools/render_wav.py input.wav out_light.png --theme light --fft 512

# White-background Log-frequency screenshot (N=1024)
python3 tools/render_wav.py input.flac out_log.png --theme light --fft 1024 --scale log

# Dark-theme screenshot
python3 tools/render_wav.py input.wav out_dark.png --theme dark --fft 512

# Simulate 7B denoiser (learn first 0.5 s as noise, then denoise) + export denoised WAV
python3 tools/render_wav.py noisy.wav out_dn.png --theme light --noise-sec 0.5 --denoise --out-wav clean.wav
```

### 2. Live Board SWD Framebuffer Capture (`../common/dump_fb.py`)

Reads the live 800×480 ARGB8888 LTDC framebuffer directly from SDRAM (`0xC0000000`, `1,536,000` bytes) over ST-LINK SWD — works with **all** STM32F769I-DISCO LCD labs (Ch4 EQ, Ch6 FFT, Ch7 Spectrogram):

```bash
# Capture directly from a connected board (press FREEZE first for a tear-free frame)
python3 ../common/dump_fb.py board_screenshot.png

# Or convert an existing GDB/OpenOCD raw memory dump:
#   (gdb) dump binary memory fb.bin 0xC0000000 0xC0177000
python3 ../common/dump_fb.py board_screenshot.png --from-bin fb.bin
```
