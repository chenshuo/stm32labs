# stm32labs

STM32 hardware labs for Digital Signal Processing (DSP) and related embedded experiments.

The DSP labs accompany these lab notes (in Chinese); chapter numbers match:

- PDF: [音频数字信号处理入门：Python 与 STM32 实验笔记](https://nuedc.org/dsp.pdf)
- Python notebooks that run in the browser: <https://www.chenshuo.com/labs/dsp/>

## Labs

### DSP

| Lab | Preview | Description |
| --- | :---: | --- |
| [`dsp/ch01-sinewave-nucleo`](dsp/ch01-sinewave-nucleo/)<br>`NUCLEO-F767ZI` | [<img src="dsp/ch01-sinewave-nucleo/ch01-sine-1khz.png" width="200" alt="1 kHz sine wave on PA5">](dsp/ch01-sinewave-nucleo/) | **Ch 1**: 48 kHz dual-DAC sine-wave generator comparing Direct Form & Gordon-Smith coupled-form oscillators (`float32`, `double`, Q31, Q15) against `sinf()`, with DWT cycle benchmarking and UART control. |
| [`dsp/ch01-am-transmit-nucleo`](dsp/ch01-am-transmit-nucleo/)<br>`NUCLEO-F767ZI` | [<img src="dsp/ch01-am-transmit-nucleo/ch01-am-540khz.png" width="200" alt="540 kHz AM waveform">](dsp/ch01-am-transmit-nucleo/) | **Ch 1**: 4.000 MS/s Medium-Wave AM melody transmitter synthesizing a 540–900 kHz RF carrier and baseband melody via coupled Gordon-Smith difference equations. |
| [`dsp/ch01-bode-disco`](dsp/ch01-bode-disco/)<br>`STM32F769I-DISCO` | [<img src="dsp/ch01-bode-disco/ch01-bode-xover-low-lcd.png" width="200" alt="Measured Bode plot of a loudspeaker crossover">](dsp/ch01-bode-disco/) | **Ch 1**: 20 Hz – 20 kHz dual-channel analog Bode plotter using 48 kHz quadrature lock-in demodulation, dual dark/white-print 800×480 LCD UI, and host DUT screenshot renderer. |
| [`dsp/ch02-convolution-disco`](dsp/ch02-convolution-disco/)<br>`STM32F769I-DISCO` | *(audio + UART)* | **Ch 2**: Real-time 22.05 kHz partitioned convolution reverb (UPOLA FFT in SDRAM) with switchable OpenAir IRs (Innocent Railway Tunnel & York Central Hall), PDM mic / Line-In auto-switching, and WM8994 headphone output. |
| [`dsp/ch03-fir-lowpass-disco`](dsp/ch03-fir-lowpass-disco/)<br>`STM32F769I-DISCO` | *(audio + UART)* | **Ch 3**: Real-time 22.05 kHz telephone-band FIR audio lab comparing 128-tap Parks–McClellan 3.4 kHz low-pass and 300–3400 Hz band-pass filters against dry pass-through. |
| [`dsp/ch03-fir-phase-nucleo`](dsp/ch03-fir-phase-nucleo/)<br>`NUCLEO-F767ZI` | [<img src="dsp/ch03-fir-phase-nucleo/ch03-fir-phase-distortion.png" width="200" alt="Linear-phase FIR vs Elliptic IIR">](dsp/ch03-fir-phase-nucleo/) | **Ch 3**: 48 kHz dual-DAC oscilloscope lab contrasting symmetric linear-phase FIR (`Remez-63`) against nonlinear-phase 4th-order Elliptic/Butterworth IIR and minimum-phase FIR on step and 3-harmonic passband waveforms. |
| [`dsp/ch04-eq-disco`](dsp/ch04-eq-disco/)<br>`STM32F769I-DISCO` | [<img src="dsp/ch04-eq-disco/ch04-eq-vshape-lcd.png" width="200" alt="7-band IIR equalizer LCD">](dsp/ch04-eq-disco/) | **Ch 4**: Real-time 48 kHz stereo 7-band IIR biquad equalizer (RBJ Audio EQ Cookbook + CMSIS-DSP DF2T) with interactive 800×480 touchscreen UI (dark/white-print themes) and host screenshot renderer. |
| [`dsp/ch04-reverb-disco`](dsp/ch04-reverb-disco/)<br>`STM32F769I-DISCO` | *(audio + UART)* | **Ch 4**: Real-time 22.05 kHz stereo Schroeder & damped IIR feedback reverb fitting entirely in internal SRAM (~45 KB) for direct comparison against Chapter 2's FIR convolution reverb. |
| [`dsp/ch04-iir-notch-disco`](dsp/ch04-iir-notch-disco/)<br>`STM32F769I-DISCO` | [<img src="dsp/ch04-iir-notch-disco/ch04-notch-howling-lcd.png" width="200" alt="Closed-loop howling suppressor LCD">](dsp/ch04-iir-notch-disco/) | **Ch 4**: Low-latency 22.05 kHz real-time automatic howling suppressor (6 cascaded 5-coeff DF2T IIR notch slots + 512-pt FFT narrowband detector), dark/white-print LCD UI, and host WAV/PNG simulator. |
| [`dsp/ch05-dtmf-disco`](dsp/ch05-dtmf-disco/)<br>`STM32F769I-DISCO` | [<img src="dsp/ch05-dtmf-disco/ch05-dtmf-10086-lcd.png" width="200" alt="DTMF decoder LCD">](dsp/ch05-dtmf-disco/) | **Ch 5**: Real-time 8 kHz DTMF decoder implementing 7+7-channel streaming Goertzel (`N = 205`, 50% overlap) with dark/white-print 800×480 LCD UI and host WAV/PNG simulator. |
| [`dsp/ch06-fft-nucleo`](dsp/ch06-fft-nucleo/)<br>`NUCLEO-F767ZI` | *(UART + dual DAC)* | **Ch 6**: Cortex-M7 DWT benchmarks (`O(N^2)` DFT vs. Radix-2 vs. CMSIS CFFT/RFFT f32/q15, dual-real packing, and Direct FIR vs. OLA FFT crossover) plus 7 dual-DAC oscilloscope demos. |
| [`dsp/ch07-spectrum-disco`](dsp/ch07-spectrum-disco/)<br>`STM32F769I-DISCO` | [<img src="dsp/ch07-spectrum-disco/ch07-fft-oboe-lcd.png" width="200" alt="FFT spectrum analyzer LCD">](dsp/ch07-spectrum-disco/) | **Ch 7**: Real-time 48 kHz windowed FFT spectrum analyzer (`N = 512..4096`, Rect/Hann/Hamming), parabolic peak interpolation tuner, THD estimator, dual dark/white-print LCD themes, and host WAV-to-PNG screenshot renderer. |
| [`dsp/ch08-spectrogram-disco`](dsp/ch08-spectrogram-disco/)<br>`STM32F769I-DISCO` | [<img src="dsp/ch08-spectrogram-disco/ch08-spec-poem-lcd.png" width="200" alt="STFT spectrogram waterfall LCD">](dsp/ch08-spectrogram-disco/) | **Ch 8**: Real-time 22.05 kHz color STFT spectrogram waterfall (4-col batched DMA2D scrolling, `N = 256..2048`, Linear/Log, dark/white-print themes), 512-pt WOLA spectral-subtraction denoiser, and host WAV-to-PNG renderer. |
| [`dsp/ch09-sampling-disco`](dsp/ch09-sampling-disco/)<br>`STM32F769I-DISCO` | [<img src="dsp/ch09-sampling-disco/ch09-alias-hw-lcd.png" width="200" alt="Physical PA4-to-PA6 aliasing LCD">](dsp/ch09-sampling-disco/) | **Ch 9**: Single-board `PA4 (DAC1 @ 180 kHz) → PA6 (ADC1 @ 8 kHz)` physical aliasing lab with folding diagram + 48 kHz real-time `(-1)^m` spectral inversion, 4–6 bit quantization, TPDF dither & 1st-order noise shaping, dark/white-print LCD UI, and host WAV/PNG simulator. |
| [`dsp/ch10-pitch-disco`](dsp/ch10-pitch-disco/)<br>`STM32F769I-DISCO` | [<img src="dsp/ch10-pitch-disco/ch10-pitch-shift-lcd.png" width="200" alt="WSOLA pitch shift and YIN LCD">](dsp/ch10-pitch-disco/) | **Ch 10**: Real-time 32 kHz dual-head WSOLA/OLA pitch shifter (`-12..+12` semitones), YIN CMNDF pitch detector, chromatic Auto-Tune & harmony modes, dual dark/white-print LCD UI, and host WAV/PNG simulator. |

## Repository Layout

- `dsp/` — Per-chapter DSP labs (self-contained CubeMX + CMake projects)
- `dsp/common/` — Shared DISCO host-simulation & screenshot utilities (`fb_draw.h` portable 800×480 ARGB8888 primitives, `host_rfft.h`, `disco_fb.py`, and `dump_fb.py` live ST-LINK SWD framebuffer capture)
- `bsp/` — Shared ST BSP drivers (STM32F769I-Discovery Audio/SDRAM/DSI LCD/FT6x06 Touch + WM8994 codec + `sFONT` bitmaps)
- `third_party/CMSIS-DSP` — ARM CMSIS-DSP git submodule (built from source, zero precompiled `.a`/`.lib` binaries)

## Cloning & Building

Clone with submodules:

```bash
git clone --recursive https://github.com/chenshuo/stm32labs.git
```

Each lab builds with `arm-none-eabi-gcc`, CMake (>= 3.22), and Ninja:

```bash
cd dsp/ch02-convolution-disco
cmake --preset Release
cmake --build --preset Release
```

## Pixel-Exact LCD Screenshots (DISCO Labs)

- **Live board capture (all DISCO LCD labs)**: dump the 800×480 ARGB8888 LTDC framebuffer directly from SDRAM (`0xC0000000`) over ST-LINK SWD without a camera:
  ```bash
  python3 dsp/common/dump_fb.py screenshot.png
  ```
- **Offline host rendering (all 8 DISCO LCD labs: Ch1 Bode, Ch4 EQ & Howling, Ch5 DTMF, Ch7 Spectrum, Ch8 Spectrogram, Ch9 Sampling, Ch10 Pitch)**: compile and run the exact same C DSP & UI code natively on Linux/macOS to generate dark or white-background print-ready PNGs (see each lab's `tools/render_*.py`).

See each lab's `README.md` for wiring, flashing, and testing instructions.
