# Chapter 1 Lab: Medium-Wave AM Melody Transmitter on NUCLEO-F767ZI

## Overview

Companion hardware experiment for Chapter 1 (`dsp/ch01-am-transmit-nucleo`) demonstrating how three **Discrete-Time Linear Time-Invariant (DLTI)** difference equations work together at **4.000 MS/s** to synthesize a near-field **Medium-Wave (MW) AM radio broadcast** playing *Ode to Joy* or *Mary Had a Little Lamb*:

1. **RF Carrier Oscillator (4.000 MS/s)**: 2nd-order Gordon-Smith coupled oscillator generating a clean 540–900 kHz sinusoidal carrier (with periodic invariant-ellipse renormalization for zero long-term amplitude drift).
2. **Baseband Melody Oscillator (62.5 kHz)**: 2nd-order Gordon-Smith coupled oscillator stepping across C5–G5 pitches (`523–784 Hz`), high enough for small portable AM radio speakers to project loudly.
3. **Note Envelope (62.5 kHz)**: 1st-order exponential decay recurrence ($\tau \approx 0.28\text{ s}$) with crisp release separation between repeated notes.

The dual 12-bit DAC updates synchronously from a single 32-bit `DAC->DHR12RD` circular DMA stream paced by `TIM6` ($108\text{ MHz} / 27 = 4{,}000{,}000\text{ Hz}$). Because $f_s = 4.0\text{ MS/s}$, the first sampling image of a 540–900 kHz carrier lands above 3.1 MHz—completely outside the MW AM broadcast band (530–1700 kHz).

## Hardware & Wiring

- **Board**: STMicroelectronics **NUCLEO-F767ZI** (`STM32F767ZIT6` @ 216 MHz)
- **PA4 (`DAC_OUT1`, Zio `D24` / `CN7 pin 17`)**:
  - AM-modulated RF output (`Buffer OFF` by default for full RF bandwidth).
  - Plug a **20–30 cm jumper wire** into `PA4` as a near-field electric antenna (micro-watt range), and/or probe with oscilloscope **CH1**.
- **PA5 (`DAC_OUT2`, Zio `D13` / `CN7 pin 10`)**:
  - Buffered baseband audio monitor $e[n]m[n]$ for oscilloscope **CH2** (compare envelope against CH1 RF carrier!) or an AC-coupled audio amplifier.
- **LEDs**:
  - `LD1` (green, `PB0`): toggles in rhythm with melody notes (or 2 Hz heartbeat in tone/carrier modes).
  - `LD2` (blue, `PB7`): ON when `PA4` output buffer is **OFF** (RF mode).
  - `LD3` (red, `PB14`): latches ON if a DAC DMA underrun occurs.

### Tuning Tips for an AM Radio

1. Default frequency is **540 kHz** (aligned to both 9 kHz Asia/Europe and 10 kHz Americas AM grids; press `f` to cycle 540 / 630 / 720 / 810 / 900 / 600 kHz to find a quiet channel locally).
2. Place the AM radio (magnetic ferrite loopstick inside) within **10 cm – 1 m** of the jumper wire antenna.
3. **USB Noise Tip**: Laptop USB switching supplies often radiate strong broadband MW buzz. If you hear hum on the radio, use a longer USB cable to keep the radio away from the laptop, or power the NUCLEO board from a USB power bank.

## Build & Flash

```bash
cmake --preset Release
cmake --build --preset Release
STM32_Programmer_CLI -c port=SWD -w build/Release/ch01-am-transmit-nucleo.elf -v -rst
```

## Controls (`USART3` 115200 8N1 & Blue USER Button)

| Input | Action |
| --- | --- |
| Blue **USER** button / `1`–`4` | Select mode (`1`: Ode to Joy, `2`: Mary Had a Little Lamb, `3`: 1 kHz Tone, `4`: Unmodulated Carrier) |
| `f` | Cycle carrier frequency (`540 / 630 / 720 / 810 / 900 / 600 kHz`) |
| `+` / `-` | Adjust modulation depth ±10% (`10%` – `100%`, default `80%`) |
| `b` | Toggle `PA4` output buffer OFF/ON (observe RF amplitude attenuation when internal buffer is enabled!) |
| `m` | Mute/unmute RF output on `PA4` |
| `p` | Print carrier frequency, mode, modulation %, CPU cycle load, and underrun count |
| `h` / `?` | Print help menu |

## Oscilloscope Capture

Mode `3` (1 kHz single-tone modulation, 540 kHz carrier, default modulation depth $m = 80\%$):

- **Cyan (`CH3`, DC-coupled, 1.00 V/div)**: `PA5` 1 kHz baseband sine wave (999.995 Hz, 2.64 Vpp), phase-locked to the upper RF envelope.
- **Yellow (`CH1`, AC-coupled, 100 mV/div, `1X` probe)**: `PA4` unbuffered 540.00 kHz AM waveform (604 mVpp under `1X` probe capacitance loading; envelope peak-to-valley ratio $\approx 9:1$, matching $(1+m)/(1-m)$ at $m = 80\%$).

![540 kHz AM waveform with 1 kHz modulation](ch01-am-540khz.png)
