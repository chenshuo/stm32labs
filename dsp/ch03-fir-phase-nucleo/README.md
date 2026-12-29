# Chapter 3: Linear-Phase FIR vs. Nonlinear-Phase IIR on NUCLEO-F767ZI

## Overview

Companion hardware lab for Chapter 3 (`Section 3.7.2`, `dsp/ch03-fir-phase-nucleo`) running on **NUCLEO-F767ZI** at **`fs = 48,000 Hz`** (`fc = 2.4 kHz`) to visualize the core concepts of Chapter 3 directly on a 2-channel oscilloscope without audio codec AC-coupling or interpolation filter artifacts:

- **Linear Phase vs. Nonlinear Phase** (Section 3.3): symmetric pre/post-ringing of linear-phase FIR (`Remez-63`) vs. asymmetric post-ringing of 4th-order Elliptic/Butterworth IIR and matched-magnitude Minimum-Phase FIR (`MinPhase-64`).
- **Passband Phase Distortion** (Experiment 3.3.1): a 3-harmonic waveform (`400 + 1200 + 2000 Hz`) whose components all lie strictly inside the flat `2.4 kHz` passband; linear-phase FIR preserves the exact waveform shape, while Elliptic IIR visibly tilts and skews it purely through phase dispersion.
- **Gibbs Phenomenon** (Section 3.4): `Rect-31` (`8.7%`), `Rect-71` (`9.1%`), and `Rect-127` (`9.8%`) prove that increasing rectangular-window taps makes ringing faster but never eliminates the ~9% Gibbs overshoot, compared side-by-side against `Hann-63` (`6.6%`) and `Bessel-4` (`1.1%`).
- **Direct Impulse Response $h[n]$**: 100 Hz impulse mode reveals symmetric FIR $h[n]$ vs. causal decaying IIR $h[n]$.

## Hardware

- **Board**: **NUCLEO-F767ZI** (`STM32F767ZIT6`, Cortex-M7 @ 216 MHz, I-Cache enabled, D-Cache disabled so no DMA cache maintenance is required)
- **Dual Simultaneous DC-Coupled 12-bit DAC** (`TIM6` @ `48 kHz`, circular DMA to `DAC->DHR12RD`, internal output buffer enabled `DAC_OUTPUTBUFFER_ENABLE`, `DAC_AMP = 1350`, ~+/-1.09 V around 1.65 V midpoint to leave headroom for >20% overshoot without rail clipping):
  - **PA4** (`DAC_OUT1`, ST Zio `D24` / `CN7` pin 17, or Morpho `CN11` pin 32): **CH1** - Linear-phase FIR
  - **PA5** (`DAC_OUT2`, ST Zio `D13` / `CN7` pin 10, or Morpho `CN11` pin 11): **CH2** - Comparison filter (IIR / Min-Phase FIR / Hann FIR / Delay-Aligned Raw Input)
  - *Note*: `PA4` and `PA5` are 3.3 V-only analog pins (not 5 V tolerant).
- **Serial Console**: **USART3** via ST-LINK Virtual COM Port (`115200 8N1`)
- **LEDs & Button**:
  - **USER button** (blue, `PC13`): cycles the 7 curated demo pairs
  - **LD1** (green, `PB0`): 2 Hz heartbeat
  - **LD2** (blue, `PB7`): toggles on each USER button press
  - **LD3** (red, `PB14`): latches ON if a DAC DMA error occurs

## Implementation Notes

- **Sample clock & DMA.** `TIM6` (`PSC = 0`, `ARR = 2249`) triggers both DAC channels synchronously at exact `48,000 Hz`. A circular buffer of `2 x 128` packed 32-bit words (`(PA5 << 16) | PA4`) feeds `DAC->DHR12RD` via `DMA1_Stream5` (`2.67 ms` per half-buffer).
- **Filter kernels.** Both channels run CMSIS-DSP single-precision floating-point filters: `arm_fir_f32` (time-reversed coefficients) for FIR modes and 2-stage transposed direct form II `arm_biquad_cascade_df2T_f32` (`{b0, b1, b2, -a1, -a2}`) for 4th-order IIR modes.
- **Test stimuli.** Square waves run at `+/-0.85` (100 Hz = 480 samples/period, 200 Hz = 240 samples/period); impulse mode emits a 2-sample `+4.5` pulse every 10 ms so $h[n]$ fills the DAC dynamic range cleanly; the 400 + 1200 + 2000 Hz 3-harmonic stimulus is played from a 120-sample LUT normalized to `0.90` peak.
- **Raw-input delay alignment (`f`).** Uses a 128-sample ring buffer matching CH1's exact linear-phase group delay `(taps - 1) / 2` so filtered and raw edges align on the oscilloscope.
- **DAC scaling.** `code = 2048 + (int32_t)(v * 1350.0f)`, clamped to `0..4095`, leaving enough headroom above the `+/-0.85` square wave for >20% Elliptic IIR overshoot without hitting the 3.3 V output-buffer rail.

## Build & Flash

```bash
cmake --preset Release
cmake --build --preset Release
STM32_Programmer_CLI -c port=SWD -w build/Release/ch03-fir-phase-nucleo.elf -v -rst
```

Requires initialized submodules (`git submodule update --init --recursive` for `third_party/CMSIS-DSP`). Under the `Release` preset, `CMSIS-DSP` builds with `-Os -DARM_MATH_LOOPUNROLL`, while `CMakeLists.txt` compiles `Core/Src/app_fir_phase.c` with `-O2`.

To regenerate filter coefficients (`Core/Inc/phase_filters.h`):

```bash
python3 tools/gen_phase_filters.py
```

## Controls (`USART3` 115200 8N1 or Blue `USER` Button)

Press the blue **USER** button (or `D` over UART) to step through 7 curated oscilloscope comparison demos, or mix and match freely:

| Key | Action |
| --- | --- |
| `USER` / `D` | Cycle 7 curated demo pairs (Square, 3-Harmonic, Min-Phase, Gibbs, Impulse, Bessel) |
| `1` - `6` | CH1 (`PA4`) Linear-phase FIR: `1`: Rect-31, `2`: Rect-71, `3`: Rect-127, `4`: Hann-63, `5`: Remez-63, `6`: Remez-127 |
| `a` - `f` | CH2 (`PA5`) Reference: `a`: Elliptic-4, `b`: Butterworth-4, `c`: Bessel-4, `d`: MinPhase-64, `e`: Hann-63, `f`: Delay-Aligned Raw Input |
| `w` | Cycle test waveform (`100 Hz Square` -> `200 Hz Square` -> `100 Hz Impulse` -> `400 Hz 3-Harmonic`) |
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

- **Demo 1 - 100 Hz Square Wave Step Response** (DC-coupled, 500 mV/div, 2.00 ms/div):
  - **Yellow (`CH1`, `PA4`)**: 63-tap linear-phase `Remez-63` FIR - strictly symmetric pre-ringing and post-ringing around every transition, measured rising overshoot **8.60%**, delayed by constant $(63-1)/2 = 31$ samples ($\approx 0.65\text{ ms}$).
  - **Cyan (`CH3`, `PA5`)**: 4th-order `Elliptic-4` IIR - zero pre-ringing before the edge, followed by a long asymmetric post-ringing tail with **21.59%** measured rising overshoot.

  ![100 Hz square wave step response: symmetric FIR vs asymmetric IIR](ch03-fir-step-ringing.png)

- **Demo 2 - Passband Phase Distortion on 400 + 1200 + 2000 Hz 3-Harmonic Wave** (DC-coupled, 1.00 V/div, 1.00 ms/div):
  - All three odd harmonics lie strictly inside the flat 2.4 kHz passband (measured peak-to-peak amplitudes are nearly identical: **2.04 Vpp** on `CH1` vs. **2.12 Vpp** on `CH3`).
  - **Yellow (`CH1`, `PA4`, `Remez-63`)** preserves the exact symmetric 3-peak flat-top waveform; **Cyan (`CH3`, `PA5`, `Elliptic-4`)** visibly tilts and skews the waveform purely from nonlinear passband group delay.

  ![400/1200/2000 Hz passband phase distortion: linear-phase FIR vs Elliptic IIR](ch03-fir-phase-distortion.png)

## Measured Performance

Measured on **STM32F767ZIT6 @ 216 MHz** (`I-Cache ON`, `D-Cache OFF`, `arm-none-eabi-gcc -mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard`, `Release` preset: `CMSIS-DSP` at `-Os -DARM_MATH_LOOPUNROLL`, `app_fir_phase.c` at `-O2`) using `DWT->CYCCNT` with IRQs disabled around one `N = 128`-sample block after a 128-sample warm-up. At `fs = 48 kHz`, the real-time budget is **4,500 cycles/sample** (`576,000 cycles` per 128-sample / `2.67 ms` half-buffer).

| Filter | CMSIS-DSP Kernel | Cycles / 128 Samples | Time / Block (us) | Cycles / Sample | 48 kHz CPU % | vs. IIR-4 |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| FIR 31 taps | `arm_fir_f32` | 13,138 | 60.8 | 102.6 | 2.28% | 4.0x |
| FIR 63 taps | `arm_fir_f32` | 23,706 | 109.8 | 185.2 | 4.12% | 7.2x |
| FIR 127 taps | `arm_fir_f32` | 44,490 | 206.0 | 347.5 | 7.72% | 13.4x |
| IIR 4th-order (2 SOS) | `arm_biquad_cascade_df2T_f32` | 3,308 | 15.3 | 25.8 | 0.57% | 1.0x |

*Note: The firmware formats the tenths digit of `Cycles / Sample` with integer truncation rather than rounding (kept above to match the serial output and book Table 3.3); `Time / Block`, `48 kHz CPU %`, and `vs. IIR-4` are computed from `Cycles / 128 Samples`.*

Key observations:

- **Linear scaling with tap count**: From 31 to 63 to 127 taps, marginal FIR cost is ~`2.55 cycles/tap/sample` (with D-Cache off and `CMSIS-DSP` at `-Os`), plus ~`23.6 cycles/sample` fixed per-sample overhead.
- **IIR efficiency**: The 4th-order (2-biquad) IIR costs `25.8 cycles/sample` (`~12.9 cycles/sample/biquad`, `0.57%` CPU), **7.2x faster** than 63-tap FIR and **13.4x faster** than 127-tap FIR.
- **Live dual-channel load**: In Demo 1 (`Remez-63` on `PA4` + `Elliptic-4` on `PA5`), the DMA callback measures `CH1 = 23,744` and `CH2 = 3,367` cycles per 128-sample block (`27,111 cycles` combined, **4.71%** of the 48 kHz budget), matching the standalone benchmark closely.
- **Optimization headroom**: Compiling `CMSIS-DSP` with `-O2`/`-O3` and enabling D-Cache (with DMA buffer cache management or a non-cacheable MPU region) would lower the per-tap cycle count further.

<details>
<summary>Raw serial benchmark output (<code>USART3 115200 8N1</code>)</summary>

```text
=== NUCLEO-F767ZI Chapter 3 Dual-DAC Linear-Phase FIR vs IIR Lab ===
  fs=48000 Hz, fc=2400 Hz, DC-coupled simultaneous 12-bit DAC
  PA4 (CN7 pin 17 / D24) : CH1 (Linear-phase FIR)
  PA5 (CN7 pin 10 / D13) : CH2 (IIR / Min-Phase / Hann / Aligned Raw)

=== Chapter 3 FIR vs IIR Benchmark (N=128 @ 216 MHz, fs=48 kHz) ===
  FIR  31 taps : 13138 cyc  (102.6 cyc/sample)
  FIR  63 taps : 23706 cyc  (185.2 cyc/sample)
  FIR 127 taps : 44490 cyc  (347.5 cyc/sample)
  IIR 4th-ord  :  3308 cyc  ( 25.8 cyc/sample)
===================================================================

[DEMO 1/7] Linear FIR (Remez-63) vs Nonlinear IIR (Ellip-4) on 100 Hz Square
[PHASE] CH1(PA4): FIR Remez-63 (equiripple)  |  CH2(PA5): IIR Elliptic-4 (nonlinear phase, 13.1% ovsh)
        Wave: 100 Hz Square (step/Gibbs)  |  cyc/128: CH1=23744, CH2=3367
```

</details>
