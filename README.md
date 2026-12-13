# stm32labs

STM32 hardware labs for Digital Signal Processing (DSP) and related embedded experiments.

## Labs

### DSP

| Lab | Board | Description |
| --- | --- | --- |
| [`dsp/ch01-sinewave-nucleo`](dsp/ch01-sinewave-nucleo/) | NUCLEO-F767ZI | Chapter 1: 48 kHz DAC sine-wave generator comparing Direct Form & Gordon-Smith coupled-form oscillators (`float32` and fixed-point Q14) against `sinf()`, with Cortex-M7 DWT cycle benchmarking and UART control. |
| [`dsp/ch02-convolution-disco`](dsp/ch02-convolution-disco/) | STM32F769I-DISCO | Chapter 2: Real-time 2.5 s tunnel convolution reverb at 22.05 kHz using 108-partition Uniformly Partitioned Overlap-Add (UPOLA) FFT convolution in SDRAM, onboard PDM microphones (DFSDM), and WM8994 headphone output. |

## Repository Layout

- `dsp/` — Per-chapter DSP labs (self-contained CubeMX + CMake projects)
- `bsp/` — Shared ST BSP drivers (e.g., STM32F769I-Discovery Audio/SDRAM + WM8994 codec)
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

See each lab's `README.md` for wiring, flashing, and testing instructions.
