# stm32labs

STM32 hardware labs for Digital Signal Processing (DSP) and related embedded experiments.

## Labs

### DSP

| Lab | Board | Description |
| --- | --- | --- |
| [`dsp/ch01-sinewave-nucleo`](dsp/ch01-sinewave-nucleo/) | NUCLEO-F767ZI | Chapter 1: 48 kHz DAC sine-wave generator comparing Direct Form & Gordon-Smith coupled-form oscillators (`float32` and fixed-point Q14) against `sinf()`, with Cortex-M7 DWT cycle benchmarking and UART control. |

## Building

Each lab is a self-contained STM32CubeMX + CMake project using `arm-none-eabi-gcc` and Ninja:

```bash
cd dsp/ch01-sinewave-nucleo
cmake --preset Release
cmake --build --preset Release
```

See each lab's `README.md` for wiring, flashing, and testing instructions.
