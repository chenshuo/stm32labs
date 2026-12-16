# Chapter 7: Real-Time Spectrogram Waterfall on STM32F769I-DISCO (Starter)

Starter project for Chapter 7 (`dsp/ch07-spectrogram-disco`) on **STM32F769I-DISCO**, pre-wired with 22.05 kHz PDM Mic / Line-In auto-switching, WM8994 headphone monitoring, SDRAM, 800×480 MIPI-DSI LCD + DMA2D + FT6x06 touchscreen BSP, and ARM CMSIS-DSP.

## Planned Features (`Core/Src/app_spec.c`)

- **7A (Main)**: Real-time color spectrogram waterfall (`viridis`/`magma` 256-color LUT + DMA2D column scrolling, selectable STFT window size `256 / 512 / 1024 / 2048`, Linear/Log frequency axis, Freeze).
- **7B (Extension)**: Real-time STFT → spectral subtraction → ISTFT overlap-add headphone denoiser.

## Build

```bash
cmake --preset Release
cmake --build --preset Release
```
