# Chapter 1: 20 Hz – 20 kHz Dual-Channel Bode Plotter on STM32F769I-DISCO

## Overview

Real-time analog frequency response analyzer (`dsp/ch01-bode-disco`) built on **Chapter 1's Gordon-Smith quadrature oscillator** and **synchronous I/Q lock-in demodulation** at **48 kHz**, displaying live **Magnitude (`+20` to `-60 dB`)** and **Phase (`+180°` to `-180°`)** Bode plots on the **800×480 DSI LCD**.

- **DSP Engine** ([bode_engine.c](Core/Src/bode_engine.c)):
  - **81 log-spaced points** (`20 Hz` to `20 kHz`, 27 points/decade).
  - Double-precision (`fpv5-d16`) **Gordon-Smith quadrature oscillator** driving `SAI1_Block_A` TX stereo excitation and exact-phase `cos(ωn)` / `sin(ωn)` demodulation.
  - Adaptive settle (`>= 1024` samples = `21.3 ms`, clearing DMA double-buffer + WM8994 pipeline group delay) followed by a periodic Hann-windowed exact-cycle I/Q correlation on **Left (`L` = Reference)** and **Right (`R` = DUT Output)** (`H(jω) = Y(jω) / X(jω)`).
  - Dividing `R / L` inherently cancels TX/RX codec latency (~47 samples) and source frequency amplitude droop, while **Through Calibration** (`L == R`) removes analog channel gain/phase mismatch.
- **WM8994 Full-Duplex Linear Audio Path** ([app_bode.c](Core/Src/app_bode.c)):
  - `SAI1_Block_A` Master TX (`CN13`, 48 kHz, `BLOCK_SIZE = 256` frames / `5.33 ms`) paired with `SAI1_Block_B` Slave RX (`CN14`, circular DMA).
  - Overrides ST BSP defaults on `IN1L`/`IN1R` (`0x18`/`0x1A = 0x010B`, `0x29`/`0x2A = 0x0020`, `0x410 = 0x0000`, `0x440 = 0x0000`, `0x400`/`0x401 = 0x01C0`) to disable the `+30 dB` boost, eliminate internal mixer loopback, turn off DRC/HPF, and restore flat `~25 kΩ` Line-In input impedance.
- **Zero-Flicker 800×480 DSI LCD UI** ([bode_ui.c](Core/Src/bode_ui.c)):
  - Dual stacked 3-decade logarithmic grids (`20–20k Hz`), incremental column-slice trace redraw with `±180°` phase wrap handling, peak / `-3 dB` summary footer, and `CLIP!` / `REF LOW!` health alerts.

## Hardware Setup & Breadboard Wiring

Connect two standard **3.5 mm TRS stereo cables** cleanly to a small breadboard (or TRS breakout adapters):

```text
CN13 (Green Audio OUT, both L & R carry identical sine excitation)
  ├──► Tip (or Ring) ──┬──► CN14 Tip  (Line-In Left  = Reference X)
  │                    └──► [ DUT IN ] ──► DUT OUT ──► CN14 Ring (Line-In Right = DUT Y)
  └──► Sleeve (GND) ────────┴────────────────────────────────────────┴──► CN14 Sleeve (GND)
```

> **Impedance & Load Note**:
> - WM8994 `IN1L` / `IN1R` Line-In presents **`~25 kΩ`** input resistance at `0 dB` gain (`0x29/0x2A = 0x0020`).
> - Keep `CN13` headphone output load (`DUT || 25 kΩ`) comfortably above **`100 Ω`** (`1 kΩ – 10 kΩ` resistor networks work best) so the headphone amplifier stays completely linear.

### Recommended Test Circuits

1. **Through Calibration (verify `0.0 dB`, `0.0°` flat line first)**:
   - Wire **CN13 Tip** directly to **both** `CN14 Tip (L)` and `CN14 Ring (R)`.
   - Trigger **Through Cal** (`c` over UART or hold Blue `USER` button `>= 1.2 s`).
2. **1st-Order RC Low-Pass (`fc ≈ 1.59 kHz`)**:
   - `R = 1 kΩ`, `C = 100 nF` (`0.1 µF`) -> expect `-3.0 dB` and `-45°` at `1.59 kHz`, rolling off at `-20 dB/dec` toward `-90°`.
3. **Series RLC Resonant Peak / Low-Pass (`f0 ≈ 5.0 kHz`)**:
   - `L = 10 mH`, `C = 100 nF`, `R_series = 100 Ω` (`Q ≈ 3.16`, take output across `C` for peaking low-pass or across `R` for bandpass peaking at `0 dB`!).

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
