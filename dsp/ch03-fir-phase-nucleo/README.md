# Chapter 3: Linear-Phase FIR vs. Nonlinear-Phase IIR on NUCLEO-F767ZI (Starter)

Starter project for the Chapter 3 dual-DAC oscilloscope lab comparing **symmetric linear-phase FIR** (and Gibbs ringing across Rectangular / Hann / Remez windows) against **nonlinear-phase IIR** step/square-wave responses on a DC-coupled dual-channel DAC.

## Hardware

- **Board**: **NUCLEO-F767ZI** (STM32F767ZIT6, Cortex-M7 @ 216 MHz)
- **Dual Simultaneous 12-bit DAC** (`TIM6` @ `48 kHz`, circular DMA to `DAC->DHR12RD`):
  - **PA4** (`DAC_OUT1`, ST Zio `D24` / `CN7` pin 17): CH1 — Linear-phase FIR
  - **PA5** (`DAC_OUT2`, ST Zio `D13` / `CN7` pin 10): CH2 — Nonlinear-phase IIR
- **Serial Console**: **USART3** via ST-LINK Virtual COM Port (`115200 8N1`)

## Status

Starter scaffold ready (currently outputs a synchronized 200 Hz square wave on both `PA4` and `PA5`). Next: add `arm_fir_f32` (31/63/127-tap Rect/Hann/Remez) on CH1 and matched `arm_biquad_cascade_df2T_f32` (Butterworth/Elliptic) on CH2.

## Build

```bash
cmake --preset Release
cmake --build --preset Release
```
