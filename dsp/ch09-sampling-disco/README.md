# Chapter 9: Sampling, Physical Aliasing, Spectral Inversion & Quantization on STM32F769I-DISCO

Real-time hardware lab for Chapter 9 (`dsp/ch09-sampling-disco`) on **STM32F769I-DISCO**, combining single-board physical DAC→ADC spectral aliasing (**9A**) with 48 kHz real-time audio listening experiments (**9B**) on an interactive 800×480 MIPI-DSI touchscreen UI (dark and print-ready white themes) plus a native host WAV/PNG simulator.

## Hardware & Wiring

- **Board**: STM32F769I-DISCO (216 MHz Cortex-M7, WM8994 audio codec, 800×480 DSI LCD + FT6x06 touch)
- **9A Physical Aliasing Loopback (Optional — 1 jumper wire on Arduino connector `CN14`)**:
  - Connect **`CN14` Pin `A1` (`PA4`, `DAC_OUT1` @ 180 kHz via `TIM6` + `DMA1_Stream5`)** directly to **`CN14` Pin `A0` (`PA6`, `ADC1_IN6` @ exact 8.000 kHz via `TIM2_TRGO` + `ADC_IRQHandler`)**.
  - Automatic jumper detection (`HW:PA4` badge when the AC RMS at `PA6` exceeds `0.04` of half scale, about `66 mV` with a 3.3 V reference; falls back cleanly to exact 8 kHz undersampling simulation `SIM:8k` if no wire is attached).
  - Zero DMA conflict with audio: `DFSDM` / `SAI1` use `DMA2` streams `0, 1, 4, 5`, while `DAC1` uses `DMA1_Stream5` and `ADC1` uses a lightweight 8 kHz `EOC` ISR.
- **9B Real-Time 48 kHz Audio**:
  - **Input**: On-board stereo PDM MEMS microphones or 3.5 mm Line-In (`CN6`, automatic source switching or manual override).
  - **Output**: 3.5 mm Headphone jack (`CN7`).

## Five Interactive Modes

| # | Mode | Sampling Rate | What You See & Hear |
| --- | --- | --- | --- |
| `0` | **ALIAS (9A)** | DAC `180 kHz` → ADC `8 kHz` | Sweep or step $f_{\text{in}} \in [0.5, 11.5]\text{ kHz}$; left plot shows the 512-pt Hann FFT of the 8 kHz sampled signal ($0\text{–}4\text{ kHz}$), right plot shows the analytical aliasing folding diagram ($Z_1, Z_2, Z_3$) with live operating point, and headphones play a gentle tone at the folded alias frequency. |
| `1` | **INVERT (9B)** | `48 kHz` → `8 kHz` → `48 kHz` | Classic `(-1)^m` "alien speech" spectral inversion: 3.5 kHz anti-alias LPF → 6× decimate → alternating sign `(-1)^m` → 6× hold + reconstruction LPF, mirroring speech around `2.0 kHz` ($f_{\text{out}} = 4.0\text{ kHz} - f_{\text{in}}$). |
| `2` | **QUANT (9B)** | `48 kHz` | Real-time 4/5/6-bit uniform mid-tread quantization truncation showing strong correlated odd-harmonic distortion spurs across `0–24 kHz`. |
| `3` | **DITHER (9B)** | `48 kHz` | Adds ±1 LSB triangular-PDF (TPDF) dither before quantization: harmonic distortion spurs vanish completely, replaced by a flat white noise floor. |
| `4` | **NSHAPE (9B)** | `48 kHz` | TPDF dither + 1st-order error-feedback noise shaping ($H_n(z) = 1 - z^{-1}$): pushes quantization noise out of the shaded `0–4 kHz` audio band toward `24 kHz` at `+20 dB/dec`. |

### Implementation Notes

- **DAC (9A)**: 1024-point sine table with linear interpolation, about `2.26 Vpp` centered at mid-supply. The automatic sweep rises at `1 kHz/s` from `0.5` to `11.5 kHz`, then restarts.
- **Alias readout (9A)**: strongest bin of the 512-point FFT, refined by parabolic interpolation in dB.
- **Audio blocks (9B)**: 256 samples (`5.33 ms`); the display uses a 1024-point Hann FFT with exponential averaging (`alpha = 0.18`).
- **INVERT filters**: second-order Butterworth low-pass at `3.5 kHz`, one before decimation and one after the hold. They are gentle, so strong input above 4 kHz still aliases.
- **SQNR readout**: the theoretical `6.02 B + 1.76 dB` for a full-scale sine, not a measurement.
- **Measured from exported WAV files** (1 kHz tone, 4 bits): compared with DITHER, NSHAPE lowers the `0–4 kHz` noise by about `10 dB` and raises the total `0–24 kHz` noise by about `3 dB`.

## Controls

- **Touchscreen (bottom 6 buttons)**:
  - `M:<MODE>`: Cycle `ALIAS → INVERT → QUANT → DITHER → NSHAPE`
  - `FREQ -` / `FREQ +` (9A) or `BITS:4b/5b/6b` / `IN:AUTO/MIC/LINE` (9B)
  - `SWEEP:ON/OFF` (9A) or `MON:ON/MUTE` (9B)
  - `FREEZE` / `RESUME`
  - `DARK` / `LIGHT` (white-background print theme)
- **Blue USER button**: Cycle modes.
- **Virtual COM UART (`115200 8N1`)**: `0..4` select mode, `[` / `]` DAC frequency ±500 Hz, `s` sweep, `b` bits, `i` input, `m` mute, `f` freeze, `t` theme, `+`/`-` volume, `p` status, `h` help.

## Building & Flashing

```bash
cmake --preset Release
cmake --build --preset Release
```

Flash `build/Release/ch09-sampling-disco.elf` with STM32CubeProgrammer or `st-flash`.

## Offline Host Screenshot & WAV Renderer

Compiles the exact same `samp_engine.c`, `samp_ui.c`, `dsp/common/fb_draw.h`, and ST `sFONT` bitmaps natively on Linux/macOS:

```bash
# 9A Physical aliasing at f_in = 6.0 kHz -> folds to 2.0 kHz (white print theme)
python3 tools/render_wav.py synth:alias ch09_alias_6k.png --mode alias --freq 6000 --theme light

# 9B 4-bit truncation vs TPDF dither vs 1st-order noise shaping on a 1 kHz test tone
python3 tools/render_wav.py synth:1000 ch09_quant.png  --mode quant  --bits 4 --theme light
python3 tools/render_wav.py synth:1000 ch09_dither.png --mode dither --bits 4 --theme light
python3 tools/render_wav.py synth:1000 ch09_nshape.png --mode nshape --bits 4 --theme light

# 9B (-1)^m "alien speech" spectral inversion on a voice recording
python3 tools/render_wav.py speech.wav ch09_invert.png --mode invert --out-wav speech_alien.wav
```
