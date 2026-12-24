# Chapter 3: Linear-Phase FIR vs. Nonlinear-Phase IIR on NUCLEO-F767ZI

## Overview

This dual-DAC oscilloscope lab (`dsp/ch03-fir-phase-nucleo`) runs on **NUCLEO-F767ZI** at **`fs = 48,000 Hz`** (`fc = 2.4 kHz`) to visualize the core concepts of Chapter 3 directly on a 2-channel oscilloscope without audio codec AC-coupling or interpolation filter artifacts:

- **Linear Phase vs. Nonlinear Phase** (Section 3.3): symmetric pre/post-ringing of linear-phase FIR (`Remez-63`) vs. asymmetric post-ringing of 4th-order Elliptic/Butterworth IIR and matched-magnitude Minimum-Phase FIR (`MinPhase-64`).
- **Passband Phase Distortion** (Experiment 3.3.1): a 3-harmonic waveform (`400 + 1200 + 2000 Hz`) whose components all lie strictly inside the flat `2.4 kHz` passband—linear-phase FIR preserves the exact waveform shape, while Elliptic IIR visibly tilts and skews it purely through phase dispersion.
- **Gibbs Phenomenon** (Section 3.4): `Rect-31` (`8.7%`), `Rect-71` (`9.1%`), and `Rect-127` (`9.8%`) prove that increasing rectangular-window taps makes ringing faster but never eliminates the ~9% Gibbs overshoot, compared side-by-side against `Hann-63` (`6.6%`) and `Bessel-4` (`1.1%`).
- **Direct Impulse Response $h[n]$**: 100 Hz impulse mode reveals symmetric FIR $h[n]$ vs. causal decaying IIR $h[n]$.

## Hardware

- **Board**: **NUCLEO-F767ZI** (STM32F767ZIT6, Cortex-M7 @ 216 MHz)
- **Dual Simultaneous DC-Coupled 12-bit DAC** (`TIM6` @ `48 kHz`, circular DMA to `DAC->DHR12RD`):
  - **PA4** (`DAC_OUT1`, ST Zio `D24` / `CN7` pin 17, or Morpho `CN11` pin 32): **CH1** — Linear-phase FIR
  - **PA5** (`DAC_OUT2`, ST Zio `D13` / `CN7` pin 10, or Morpho `CN11` pin 11): **CH2** — Comparison filter (IIR / Min-Phase FIR / Hann FIR / Delay-Aligned Raw Input)
  - *Note*: `PA4` and `PA5` are 3.3 V-only analog pins (not 5 V tolerant).
- **Serial Console**: **USART3** via ST-LINK Virtual COM Port (`115200 8N1`)

## Build & Flash

```bash
cmake --preset Release
cmake --build --preset Release
STM32_Programmer_CLI -c port=SWD -w build/Release/ch03-fir-phase-nucleo.elf -v -rst
```

To regenerate filter coefficients (`Core/Inc/phase_filters.h`):

```bash
python3 tools/gen_phase_filters.py
```

## Controls (`USART3` 115200 8N1 or Blue `USER` Button)

Press the blue **USER** button (or `D` over UART) to step through 7 curated oscilloscope comparison demos, or mix and match freely:

| Key | Action |
| --- | --- |
| `USER` / `D` | Cycle 7 curated demo pairs (Square, 3-Harmonic, Min-Phase, Gibbs, Impulse, Bessel) |
| `1` – `6` | CH1 (`PA4`) Linear-phase FIR: `1`: Rect-31, `2`: Rect-71, `3`: Rect-127, `4`: Hann-63, `5`: Remez-63, `6`: Remez-127 |
| `a` – `f` | CH2 (`PA5`) Reference: `a`: Elliptic-4, `b`: Butterworth-4, `c`: Bessel-4, `d`: MinPhase-64, `e`: Hann-63, `f`: Delay-Aligned Raw Input |
| `w` | Cycle test waveform (`100 Hz Square` → `200 Hz Square` → `100 Hz Impulse` → `400 Hz 3-Harmonic`) |
| `r` | Re-run Cortex-M7 DWT cycle benchmark (`FIR 31/63/127` vs `IIR 4th-order`) |
| `p` / `h` | Print current configuration & cycles / show help |

### Demo Sequence

| Demo | CH1 (`PA4`) | CH2 (`PA5`) | Input | What to look for |
| --- | --- | --- | --- | --- |
| 1 | `Remez-63` | `Elliptic-4` | 100 Hz square | Symmetric vs. one-sided ringing |
| 2 | `Remez-63` | `Elliptic-4` | 400 + 1200 + 2000 Hz | Waveform skew caused by phase alone |
| 3 | `Remez-63` | `MinPhase-64` | 100 Hz square | Pre-ringing comes from linear phase, not from FIR filters as such |
| 4 | `Rect-71` | `Hann-63` | 100 Hz square | Gibbs overshoot vs. a tapered window |
| 5 | `Rect-127` | `Hann-63` | 100 Hz square | More taps give faster ringing, not less overshoot |
| 6 | `Remez-63` | `Elliptic-4` | 100 Hz impulse | `h[n]` seen directly |
| 7 | `Remez-63` | `Bessel-4` | 100 Hz square | An IIR filter with nearly flat group delay |

## Oscilloscope Captures

- **Demo 1 — 100 Hz Square Wave Step Response** (DC-coupled, 500 mV/div, 2.00 ms/div):
  - **Yellow (`CH1`, `PA4`)**: 63-tap linear-phase `Remez-63` FIR — strictly symmetric pre-ringing and post-ringing around every transition, measured rising overshoot **8.60%**, delayed by constant $(63-1)/2 = 31$ samples ($\approx 0.65\text{ ms}$).
  - **Cyan (`CH3`, `PA5`)**: 4th-order `Elliptic-4` IIR — zero pre-ringing before the edge, followed by a long asymmetric post-ringing tail with **21.59%** measured rising overshoot.

  ![100 Hz square wave step response: symmetric FIR vs asymmetric IIR](ch03-fir-step-ringing.png)

- **Demo 2 — Passband Phase Distortion on 400 + 1200 + 2000 Hz 3-Harmonic Wave** (DC-coupled, 1.00 V/div, 1.00 ms/div):
  - All three odd harmonics lie strictly inside the flat 2.4 kHz passband (measured peak-to-peak amplitudes are nearly identical: **2.04 Vpp** on `CH1` vs. **2.12 Vpp** on `CH3`).
  - **Yellow (`CH1`, `PA4`, `Remez-63`)** preserves the exact symmetric 3-peak flat-top waveform; **Cyan (`CH3`, `PA5`, `Elliptic-4`)** visibly tilts and skews the waveform purely from nonlinear passband group delay.

  ![400/1200/2000 Hz passband phase distortion: linear-phase FIR vs Elliptic IIR](ch03-fir-phase-distortion.png)
