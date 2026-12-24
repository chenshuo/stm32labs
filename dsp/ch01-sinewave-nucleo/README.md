# Chapter 1: Dual-Channel 48 kHz Oscillator Comparison on NUCLEO-F767ZI

## Overview

Companion hardware lab for Chapter 1 (`Section 1.8.3`, `dsp/ch01-sinewave-nucleo`) using **both** synchronized 12-bit DAC channels on the **NUCLEO-F767ZI** at an exact **48 kHz** sample rate:

- **`PA4` (`DAC_OUT1`, CN7 pin 17 / D24) — 32-bit Phase-Accumulator DDS Reference** (crystal-locked, 11.2 μHz resolution):
  - **Square** (rising edge synchronized to $n=0$, ideal oscilloscope trigger)
  - **Sawtooth**
  - **16,384-entry 12-bit full-cycle Sine LUT** ($\text{sin}(\omega n)$, quadrature to `PA5` for XY Lissajous circle display)
- **`PA5` (`DAC_OUT2`, CN7 pin 10 / D13) — 10 Selectable Sine Algorithms (`0`–`9`)**:
  0. **`libm sinf()` reference** (phase accumulator + single-precision polynomial trig)
  1. **Direct Form Q15** (Q1.14 coefficient, Q15 state)
  2. **Rotation Matrix Q15** (rounded `cos`/`sin` Q15 matrix)
  3. **Gordon-Smith Q15 (truncating)** (arithmetic shift without rounding -> shows $+0.5\,\text{LSB}/\varepsilon$ DC bias)
  4. **Gordon-Smith Q15 (rounding)** (`+ (1 << 14)` before `>> 15` -> eliminates DC bias)
  5. **Direct Form Q31** (Q1.30 coefficient, Q31 state)
  6. **Gordon-Smith Q31** (book primary recommendation, default)
  7. **Direct Form `float32`**
  8. **Gordon-Smith `float32`**
  9. **Gordon-Smith `double`** (hardware double-precision FPU on Cortex-M7)

On startup (and on pressing `r`), the firmware runs a Cortex-M7 `DWT->CYCCNT` **1,000,000-sample** benchmark across all 10 `PA5` algorithms and the 3 `PA4` DDS waveforms.

## Hardware

- **Board**: STMicroelectronics **NUCLEO-F767ZI** (`STM32F767ZIT6` @ 216 MHz, I-Cache enabled)
- **DAC Channels**: Synchronous 32-bit DMA (`DAC->DHR12RD` = `(PA5 << 16) | PA4`), `TIM6` ($108\text{ MHz} / 2250 = 48{,}000\text{ Hz}$), amplitude $A = 0.8$ (`410..3686`, ~0.33–2.97 V at 3.3 V VREF to avoid rail clipping; 3.3 V max, not 5 V tolerant):
  - **CH1 / Trigger (`PA4`)**: **CN7 pin 17** (`D24`)
  - **CH2 / Oscillator Under Test (`PA5`)**: **CN7 pin 10** (`D13`; green `LD1` is on `PB0`, so `PA5` has no LED load conflict)
- **Serial Console**: **USART3** (`PD8` TX / `PD9` RX) via **ST-LINK Virtual COM Port** (`115200 8N1`)
- **LEDs & Button**:
  - **USER button** (blue, `PC13`): cycles `PA5` mode `0` → `9`
  - **LD1** (green, `PB0`): 2 Hz heartbeat
  - **LD2** (blue, `PB7`): toggles on each USER button press
  - **LD3** (red, `PB14`): latches ON if a DAC DMA underrun occurs

## Implementation Notes

- **Sample clock.** `TIM6` runs with `PSC = 0`, `ARR = 2249` and triggers both DAC channels in hardware, so software latency adds no jitter. 48 kHz divides the 108 MHz timer clock exactly; 44.1 kHz does not.
- **DMA.** A circular buffer of 2 x 128 packed words feeds `DAC->DHR12RD`. The half-transfer and transfer-complete interrupts each refill the half that has just been played.
- **DAC codes.** Q31 output is converted with `(x31 >> 20) + 2048` and Q15 with `(x15 >> 4) + 2048`, then clamped to `0..4095`.
- **Why the sine table has 16,384 entries.** A full-scale 12-bit sine has an amplitude of 2048 codes and is steepest at the zero crossing, where one table step changes the output by `2048 * 2*pi / N` codes. `N = 16384` gives 0.79 LSB, so no code is skipped; `N = 4096` would give 3.1 LSB. One quadrant (4096 entries, 8 KB) would be enough by symmetry, but the full 32 KB table keeps the code simple.
- **Trigger jitter.** Square-wave edges can only fall on sample instants. At 20, 60, 100 or 1000 Hz the period is a whole number of samples and the edges are steady; at 440 Hz they move by up to one sample (20.8 us), while the average frequency stays exact.

## Build & Flash

```bash
cmake --preset Release
cmake --build --preset Release
STM32_Programmer_CLI -c port=SWD -w build/Release/nucleo-sinewave.elf -v -rst
```

## Controls (`USART3` 115200 8N1)

| Key | Action |
| --- | --- |
| `0` – `9` | Select `PA5` oscillator (`0`: `sinf`, `1`: DF-Q15, `2`: RotMat-Q15, `3`: GS-Q15 trunc, `4`: GS-Q15 round, `5`: DF-Q31, `6`: GS-Q31, `7`: DF-f32, `8`: GS-f32, `9`: GS-f64) |
| **USER** btn | Cycle `PA5` mode `0` – `9` |
| `w` | Cycle `PA4` DDS reference (`Square` → `Sawtooth` → `Sine LUT 16384`) |
| `a` – `f` | Preset frequency: `a` = 20 Hz, `b` = 60 Hz, `c` = 100 Hz, `d` = 440 Hz, `e` = 1 kHz, `f` = 5 kHz |
| `s` | Toggle stepped frequency sweep (100 Hz – 20 kHz, 1 s per step) |
| `r` | Re-run the 1,000,000-sample DWT cycle benchmark |
| `p` | Print current configuration & block cycle count |
| `h` / `?` | Print help menu |

### Oscilloscope Experiments to Observe

- **20 Hz (`a`) Triggered on `PA4` Square (`w`)**:
  - Mode `1` (**Direct Form Q15**): stalls at constant ~2.97 V DC (`2*cos(w)` rounds to `2.0`).
  - Mode `2` (**RotMat Q15**): visibly decays toward 1.65 V midpoint ($\det < 1$).
  - Mode `3` vs `4` (**GS Q15 trunc vs round**): switching `3` ↔ `4` makes the $+0.5\,\text{LSB}/\varepsilon$ (~+19 mV) DC offset jump into view / vanish.
  - Mode `6` (**GS Q31**): rock-steady amplitude and zero DC offset.
- **100 Hz (`c`) Drift & XY Lissajous**:
  - Trigger on `PA4` Square: Mode `1` (**Direct Form Q15**, ~103–104 Hz) glides continuously across the screen relative to `PA4` (~3–4 cycles/s), whereas Mode `6` (**GS Q31**) stays locked. Switch `PA4` to **Sine LUT (`w`)** and put the scope in **XY mode** to watch a stationary circle for Mode `6`/`9` vs a spinning/collapsing Lissajous figure for Mode `1`/`2`.
- **440 Hz (`d`) / 1 kHz (`e`) Divergence**:
  - Mode `2` (**RotMat Q15**) has $\det > 1$ at both 440 Hz and 1 kHz and grows to full-scale rail clipping within 2 seconds.

### Oscilloscope Captures

Direct `PA5` (`DAC_OUT2`) captures with no external reconstruction filter:

- **1 kHz normal sine** (48 samples/cycle at 48 kHz, zero-order hold steps visible; 999.995 Hz, 2.96 Vpp):

  ![1 kHz sine wave on PA5](ch01-sine-1khz.png)

- **Direct Form Q15 at 100 Hz** (frequency shifts to 104.347 Hz due to Q15 quantization of $2\cos\omega$):

  ![Direct Form Q15 at 100 Hz](ch01-sine-104hz.png)

- **Rotation Matrix Q15 at 440 Hz** (diverges to 3.32 Vpp rail clipping, 439.961 Hz):

  ![Rotation Matrix Q15 at 440 Hz](ch01-sine-440hz.png)
