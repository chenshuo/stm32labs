# Chapter 1: Digital Sine-Wave Oscillator on NUCLEO-F767ZI

## Overview

This lab implements a real-time **48 kHz** sine-wave signal generator on the STM32 internal 12-bit DAC and compares five digital oscillator algorithms (corresponding to Chapter 1 DLTI oscillators):

1. **Direct Form (`float32`)**: $y[n] = (2\cos\omega)\,y[n-1] - y[n-2]$
2. **Gordon-Smith Coupled Form (`float32`)**: $x \leftarrow x - \varepsilon y,\; y \leftarrow y + \varepsilon x$ where $\varepsilon = 2\sin(\omega/2)$
3. **Direct Form (fixed-point Q14)**: Q14 coefficient and Q14 state with saturating arithmetic (`__SSAT`)
4. **Gordon-Smith Coupled Form (fixed-point Q14)**: Q14 coupled-form recurrence with saturating arithmetic
5. **`libm` `sinf()` reference**: phase accumulator calling `sinf()`

On startup (and on demand), the firmware runs a Cortex-M7 DWT cycle-counter benchmark across all five modes and outputs the results over the ST-LINK Virtual COM port. You can switch oscillator modes, select preset frequencies (20 Hz to 5 kHz), or run a stepped frequency sweep (100 Hz to 20 kHz) to inspect waveform quality, low-frequency numerical stability, and CPU cost.

## Hardware

- **Board**: STMicroelectronics **NUCLEO-F767ZI** (Nucleo-144, STM32F767ZIT6, ARM Cortex-M7 @ 216 MHz, I-Cache enabled)
- **DAC Output**: **PA4** (`DAC_OUT1`, ST Zio **D24** / **CN7 pin 17**, or ST morpho **CN11 pin 32**; note: 3.3 V only, not 5 V tolerant)
  - 12-bit right-aligned, internal output buffer enabled
  - Midpoint `2048`, amplitude `±1800` (approx. 0.2 V – 3.1 V at 3.3 V VREF, avoiding rail clipping)
- **Serial Console**: **USART3** (`PD8` TX / `PD9` RX) via the onboard **ST-LINK Virtual COM Port** (`115200 8N1`)
- **Onboard UI**:
  - **USER button** (blue, `PC13`): cycles through the 5 oscillator modes
  - **LD1** (green): 2 Hz heartbeat LED
  - **LD2** (blue): toggles on each USER button press

## Implementation

- **Exact 48 kHz Sample Clock**: SYSCLK runs at 216 MHz (`APB1` timer clock = 108 MHz). **TIM6** (`PSC = 0`, `ARR = 2249`) triggers `TIM_TRGO_UPDATE` at $108\text{ MHz} / 2250 = 48{,}000\text{ Hz}$.
- **Ping-Pong DMA Streaming**: **DMA1 Stream 5 (Channel 7)** streams a 256-sample `uint16_t` circular buffer (`2 × 128` samples) to `DAC_CHANNEL_1` paced by `TIM6_TRGO`. The half-transfer (`HAL_DAC_ConvHalfCpltCallbackCh1`) and transfer-complete (`HAL_DAC_ConvCpltCallbackCh1`) callbacks refill the inactive 128-sample half-buffer (~2.67 ms per block) and record the block execution time using `DWT->CYCCNT`.
- **Code Layout**:
  - `nucleo-sinewave.ioc` & `Core/Src/{main,dac,dma,tim,usart,gpio}.c`: CubeMX peripheral initialization
  - `Core/Src/app_osc.c` & `Core/Inc/app_osc.h`: all 5 oscillator implementations, DWT benchmark, LED/button handling, and UART CLI

## Build & Flash

### Prerequisites

- `arm-none-eabi-gcc`
- `cmake` (>= 3.22) and `ninja`
- A flashing tool such as `STM32_Programmer_CLI`, `openocd`, or `st-flash`

### Build

Use the `Release` preset when measuring cycle counts:

```bash
cmake --preset Release
cmake --build --preset Release
```

(`Debug` preset is also available via `cmake --preset Debug && cmake --build --preset Debug`.)

### Flash

Using STM32CubeProgrammer CLI:

```bash
STM32_Programmer_CLI -c port=SWD -w build/Release/nucleo-sinewave.elf -v -rst
```

Or using OpenOCD:

```bash
openocd -f board/st_nucleo_f7.cfg -c "program build/Release/nucleo-sinewave.elf verify reset exit"
```

## How to Test

1. Connect the **NUCLEO-F767ZI** ST-LINK USB port to your host PC.
2. Open the ST-LINK Virtual COM port at **115200 8N1**, for example:
   ```bash
   picocom -b 115200 /dev/ttyACM0
   ```
3. Press the black **RESET** button on the board. You will see the startup banner, the DWT cycle benchmark table for all 5 modes, and the command menu.
4. Connect an oscilloscope probe to **PA4** (**CN7 pin 17 / D24** on ST Zio, or **CN11 pin 32** on ST morpho) and **GND** (you can also AC-couple PA4 through a series capacitor into an audio line-in or spectrum analyzer).
5. Control the generator via single-key commands in the serial terminal (or press the blue **USER** button to cycle modes):

| Key | Action |
| --- | --- |
| `1` – `5` | Select oscillator mode (1: Direct `f32`, 2: Coupled `f32`, 3: Direct Q14, 4: Coupled Q14, 5: `sinf()`) |
| `a` – `e` | Preset frequency: `a` = 20 Hz, `b` = 100 Hz, `c` = 440 Hz, `d` = 1 kHz, `e` = 5 kHz |
| `s` | Toggle stepped frequency sweep (100 Hz – 20 kHz, 1 s per step) |
| `r` | Re-run the DWT cycle benchmark |
| `h` | Print help menu |

### Things to Observe

- **CPU Cost (`r`)**: Compare `cycles/sample` between recursive oscillators (Direct / Gordon-Smith) and `sinf()`.
- **Low-Frequency Quantization (`a` = 20 Hz)**: Switch between mode `3` (Direct Form Q14) and mode `4` (Gordon-Smith Coupled Q14) at 20 Hz to observe how pole quantization affects the Direct Form when $\omega \ll 1$, whereas the coupled form remains well-behaved.
- **Zero-Order Hold Staircase (`e` = 5 kHz or `s` sweep)**: Notice the DAC ZOH steps at higher frequencies since there is no analog reconstruction filter on PA4.
