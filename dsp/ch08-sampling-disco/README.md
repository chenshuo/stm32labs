# Chapter 8: Sampling, Aliasing & Quantization on STM32F769I-DISCO (Starter)

Starter project for Chapter 8 (`dsp/ch08-sampling-disco`) on **STM32F769I-DISCO**, pre-wired with 48 kHz PDM Mic / Line-In auto-switching, WM8994 headphone output, SDRAM, 800×480 MIPI-DSI LCD + FT6x06 touchscreen BSP, and ARM CMSIS-DSP.

## Planned Features (`Core/Src/app_sampling.c`)

- **8A (Physical Aliasing)**: Single-board `CN14` `A1 (PA4, DAC_OUT1) → A0 (PA6, ADC1_IN6)` loopback sweeping 1–12 kHz at high DAC rate while undersampling at 8 kHz on `ADC1`, displaying spectral folding on the 800×480 LCD.
- **8B (Audio Listening Demos)**:
  - `(-1)^n` spectrum inversion ("alien voice")
  - Real-time 4–6 bit quantization with toggleable **None / TPDF dither / 1st-order error-feedback noise shaping**

## Build

```bash
cmake --preset Release
cmake --build --preset Release
```
