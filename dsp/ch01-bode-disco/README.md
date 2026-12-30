# Chapter 1: 20 Hz – 20 kHz Dual-Channel Bode Plotter on STM32F769I-DISCO

## Overview

Real-time analog frequency response analyzer (`dsp/ch01-bode-disco`) built on **Chapter 1's Gordon-Smith quadrature oscillator** and **synchronous I/Q lock-in demodulation** at **48 kHz**, displaying live **Magnitude (`+20` to `-60 dB`)** and **Phase (`+180°` to `-180°`)** Bode plots on the **800×480 DSI LCD**.

- **DSP Engine** ([bode_engine.c](Core/Src/bode_engine.c)):
  - **81 log-spaced points** (`20 Hz` to `20 kHz`, 27 points/decade).
  - Double-precision (`fpv5-d16`) **Gordon-Smith quadrature oscillator** driving `SAI1_Block_A` TX stereo excitation and exact-phase `cos(ωn)` / `sin(ωn)` demodulation.
  - Adaptive settle (`>= 1024` samples = `21.3 ms`, clearing DMA double-buffer + WM8994 pipeline group delay) followed by a periodic Hann-windowed exact-cycle I/Q correlation on **Left (`L` = Reference)** and **Right (`R` = DUT Output)** (`H(jω) = Y(jω) / X(jω)`).
  - Dividing `R / L` inherently cancels TX/RX codec latency (~47 samples) and source frequency amplitude droop, while **Through Calibration** (`L == R`) removes analog channel gain/phase mismatch.
- **WM8994 Full-Duplex Linear Audio Path** ([app_bode.c](Core/Src/app_bode.c)):
  - `SAI1_Block_A` Master TX (`CN7`, 48 kHz, `BLOCK_SIZE = 256` frames / `5.33 ms`) paired with `SAI1_Block_B` Slave RX (`CN6`, circular DMA).
  - Overrides ST BSP defaults on `IN1L`/`IN1R` (`0x18`/`0x1A = 0x010B`, `0x29`/`0x2A = 0x0020`, `0x410 = 0x0000`, `0x440 = 0x0000`, `0x400`/`0x401 = 0x01C0`) to disable the `+30 dB` boost, eliminate internal mixer loopback, turn off DRC/HPF, and restore flat `~25 kΩ` Line-In input impedance.
- **Zero-Flicker 800×480 DSI LCD UI** ([bode_ui.c](Core/Src/bode_ui.c)):
  - Dual stacked 3-decade logarithmic grids (`20–20k Hz`), incremental column-slice trace redraw with `±180°` phase wrap handling, peak / `-3 dB` summary footer, and `CLIP!` / `REF LOW!` health alerts.

### Implementation Notes

- **Why the WM8994 registers are overridden.** For `INPUT_DEVICE_INPUT_LINE_1` the ST BSP leaves several settings that ruin the measurement, so `app_bode.c` rewrites them over I2C right after `BSP_AUDIO_OUT_Init()`:

  | Register | BSP default | Value written |
  | --- | --- | --- |
  | `0x18` / `0x1A` | `0x000B`, already unmuted at 0 dB; rewritten with the volume-update bit so the gain is certain to take effect | `0x010B` |
  | `0x29` / `0x2A` | `0x0035`: +30 dB boost (input resistance drops to about 1.3 kΩ and clips easily) and `MIXOUT` fed back into `MIXIN` | `0x0020` |
  | `0x400` / `0x401` | ADC digital volume follows the BSP volume setting | `0x01C0` (0.0 dB) |
  | `0x410` | ADC digital high-pass filter enabled (`0x1800`) | `0x0000` |
  | `0x440` | `AIF1 DRC1` compressor enabled (`0x00DB`) | `0x0000` |

- **Start-up order.** Initialize SDRAM and the DSI LCD before audio so they do not steal DMA cycles. Arm the circular RX DMA on the synchronous slave `SAI1_Block_B` before the master `SAI1_Block_A` starts its clocks.
- **Quadrature reference.** The Gordon-Smith states are not exactly 90° apart, so the sine reference is recovered as `s[n] = (y[n] - eps/2 * x[n]) / cos(w/2)`, with `c[n] = x[n]`.
- **Measurement window.** A second Gordon-Smith oscillator generates the periodic Hann window `w[m] = 1 - cos(2*pi*m/N)`, so no trigonometric function runs in the sample loop. At 20 Hz the window is 2 cycles (100 ms), which is also 5 cycles of 50 Hz and 6 cycles of 60 Hz; together with the window this rejects ADC offset and mains hum.

## Hardware Setup & Breadboard Wiring

Connect two standard **3.5 mm TRS stereo cables** to a breadboard (or TRS breakout adapters). Because `CN7` outputs the exact same 48 kHz sine excitation on both `L` and `R`, wire `L → L` directly as the phase/amplitude reference $X(\mathrm{j}\omega)$ and route `R` through the grounded 2-port DUT (drawn as a general T-network; common RC/RLC low-pass circuits are the $Z_2 = 0$ special case) and an SPDT `MEAS / CAL` switch (or jumper wire):

![Bode plotter wiring diagram](bode-wiring.svg)

- **`SW = MEAS`**: `CN6 R` measures the DUT output $Y(\mathrm{j}\omega)$, computing $H(\mathrm{j}\omega) = Y(\mathrm{j}\omega) / X(\mathrm{j}\omega)$.
- **`SW = CAL` (Optional through calibration)**: `CN6 R` bypasses the DUT directly to `CN7 R`, so both `L → L` and `R → R` run straight through—calibrating out **both** DAC and ADC L/R gain/phase mismatch in a single sweep (keep DUT input impedance $\ge 1\,\text{k}\Omega$ so the parallel DUT load on `CN7 R` is negligible, or disconnect the DUT during calibration).

> **Calibration Warning (Optional, but Harmful if Miswired)**:
> - Through calibration is **optional**: dividing $Y/X$ already cancels the ~47-sample codec pipeline delay even with `CAL:OFF`, and the WM8994's symmetric L/R channels typically match within a few tenths of a dB without calibration.
> - **Never run calibration with `SW` still on `MEAS` or with miswired cables**: the firmware will record $H_{\text{DUT}}(\mathrm{j}\omega)$ (or the wiring error) as the calibration baseline, distorting all subsequent measurements—or canceling the DUT out to a flat `0 dB / 0°` line. Press `k` over UART at any time to clear calibration back to unity.

> **Impedance & Load Note**:
> - WM8994 `IN1L` / `IN1R` Line-In presents **`~25 kΩ`** input resistance at `0 dB` gain (`0x29/0x2A = 0x0020`).
> - Keep `CN7` headphone output load (`DUT || 25 kΩ`) comfortably above **`100 Ω`** (`1 kΩ – 10 kΩ` resistor networks work best) so the headphone amplifier stays completely linear.

### Recommended Test Circuits

1. **Through Calibration *(optional — verify `0.0 dB`, `0.0°` flat line first)***:
   - Flip **`SW` to `CAL`** (or temporarily jumper `CN7 Ring` directly to `CN6 Ring`, with `CN7 Tip` wired to `CN6 Tip`).
   - Trigger **Through Cal** (`c` over UART or hold Blue `USER` button `>= 1.2 s`), then switch back to **`MEAS`** before measuring a DUT (or skip calibration and stay in `CAL:OFF`).
2. **1st-Order RC Low-Pass / High-Pass (`fc ≈ 796 Hz`)**:
   - `R = 2 kΩ`, `C = 100 nF`. Low-pass: `Z1 = R`, `Z3 = C`, output across `C`. High-pass: swap the two parts, output across `R`. `Z2` is a plain wire in both.
   - Expect `-3 dB` at `fc` with `-45°` (low-pass) or `+45°` (high-pass), and a slope of 20 dB/dec in the stop band.
3. **Series RLC Resonant Peak / Low-Pass (`f0 ≈ 5.0 kHz`)**:
   - `L = 10 mH`, `C = 100 nF`, `R_series = 100 Ω` (`Q ≈ 3.16`, take output across `C` for peaking low-pass or across `R` for bandpass peaking at `0 dB`!).
   - Across `C`, expect a peak of about `+10 dB`, phase passing `-90°` at `f0`, then `-40 dB/dec` toward `-180°`. For high-Q circuits lower the drive from `50%` to `20% – 30%` to keep the ADC from clipping.
   - These are calculated values; this circuit has not been measured on the board yet.
4. **Off-the-shelf loudspeaker crossover**: see the measurements below.

## Measured Results

Live framebuffer captures from the board (`LIGHT` theme, `CAL:OFF`, 50% drive).

### RC Filters (`R = 2 kΩ`, `C = 100 nF`)

| Low-pass | High-pass |
| :---: | :---: |
| ![Measured RC low-pass Bode plot](ch01-bode-rc-low-lcd.png) | ![Measured RC high-pass Bode plot](ch01-bode-rc-high-lcd.png) |
| `-3 dB` at **854 Hz** | `-3 dB` at **871 Hz** |

Both cutoffs are above the nominal 796 Hz because the `~25 kΩ` Line-In input resistance is in parallel with `R`: 2 kΩ becomes 1.85 kΩ, which gives 859 Hz, within about 1.5% of the measurements. The same loading contributes to the `-0.3 dB` low-frequency level of the low-pass.

### Loudspeaker Crossover (No Speakers Connected)

| Low-pass output | High-pass output (measured at the `-` terminal) |
| :---: | :---: |
| ![Measured crossover low-pass output](ch01-bode-xover-low-lcd.png) | ![Measured crossover high-pass output](ch01-bode-xover-high-lcd.png) |
| Peak **+7.5 dB** at **3.26 kHz** | Peak **+7.2 dB** at **8.43 kHz** |

- The peaks come from the crossover's inductors and capacitors resonating with almost no load. With speakers connected they would be much lower, but the headphone output cannot drive a load of a few ohms.
- The on-screen `-3dB` value is relative to the peak, so it is not the cutoff frequency when the response has a peak.
- On this crossover the high-pass `+` output is connected to the input `-` (ground), so only the `-` output can be measured. A tweeter wired as marked gets the opposite polarity: add 180° to the phase shown. Check with a multimeter before wiring, so that the `CN7` output is not shorted to ground.
- Below 200 Hz the high-pass output is under `-60 dB`, at the bottom of the plot, so ignore the small phase ripple there.

## Build & Flash

### Prerequisites

- `arm-none-eabi-gcc`, `cmake` (>= 3.22), and `ninja`
- Flashing tool (`STM32_Programmer_CLI` or `openocd`)

### Build

```bash
cmake --preset Release
cmake --build --preset Release
```

### Flash

```bash
STM32_Programmer_CLI -c port=SWD -w build/Release/ch01-bode-disco.elf -v -rst
```

## Controls (`USART1` 115200 8N1 & Blue USER Button)

| Input | Action |
| --- | --- |
| Blue **USER** button (short press) | Pause (`HOLD`) / Resume (`LIVE`) or restart after single-shot |
| Blue **USER** button (hold `>= 1.2 s`) | Start **Through Calibration** sweep (`short L == R`) |
| `s` / `S` | Start or restart sweep from `20 Hz` |
| `p` / `Space` | Toggle Pause / Resume (`HOLD` <-> `LIVE`) |
| `c` / `C` | Start **Through Calibration** sweep (`short L == R`) |
| `k` | Clear calibration back to unity reference |
| `K` | Toggle `Continuous` loop vs `Single-Shot` sweep |
| `d` / `D` | Dump all 81 points (`idx,freq_hz,mag_db,phase_deg,ref_dbfs,flags`) as CSV |
| `t` | Toggle color theme (`DARK` / white print-ready `LIGHT`) |
| `+` / `-` | Adjust TX excitation drive amplitude (`10% – 90%`, default `50%`) |
| `h` / `?` | Print UART help menu and current sweep summary |

## Pixel-Exact Screenshots (No Camera Needed)

```bash
# Run the exact 48 kHz lock-in sweep on a simulated DUT -> white-background print PNG
python3 tools/render_bode.py bode_rlc_light.png --dut rlc:1000:2.5 --theme light
python3 tools/render_bode.py bode_rc_light.png  --dut rc:1000 --theme light

# Or capture directly from a connected board over ST-LINK SWD
python3 ../common/dump_fb.py board_screenshot.png
```
