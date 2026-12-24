# Chapter 4: Real-Time IIR Notch & Automatic Howling Suppressor on STM32F769I-DISCO

Real-time **22.05 kHz** low-latency (`BLOCK_SIZE = 128`, `5.80 ms`) cascaded IIR notch filter & **Notch-Filter-Based Howling Suppression (NHS)** lab on **STM32F769I-DISCO**, matching Chapter 4 (`§4.2` 5-coefficient IIR notch & `§4.3.2` closed-loop microphone howling suppression).

## Features

- **Cascaded 5-Coefficient IIR Notch Bank (`notch_engine.c`)**:
  - Up to **6 cascaded 2nd-order DF2T notch slots** designed online via Chapter 4 eq. (`eq:notch`, matching `scipy.signal.iirnotch`), with selectable quality factor **`Q = 20 / 30 / 60`** (default `Q = 30`).
- **Real-Time 512-pt FFT Howling Detector**:
  - Evaluates narrowband peak prominence (`> 15 dB` over local background floor, `> -45 dBFS`, `> 6 dB` narrowband shoulder, `>= 6` consecutive frames ≈ `70 ms` persistence) on the post-notch spectrum (`300–9500 Hz`), refines $f_0$ via 3-point parabolic dB interpolation, and deploys a notch slot automatically about 0.1 s after the peak appears.
  - The FFT (Hann window) runs every 2 blocks (`11.6 ms`). Detection pauses for 8 frames (`~93 ms`) after a notch is inserted so the loop can settle, and a new peak within `±45 Hz` of an existing notch is merged into that slot.
- **Safety Output Stage**:
  - Adjustable digital loop gain (`0.1x–16.0x`), soft limiter (`tanhf`), and 16-bit saturation (`__SSAT`).
  - **Safety Warning**: Connect a desktop speaker to 3.5 mm Line-Out for closed-loop acoustic feedback experiments — **do NOT wear in-ear headphones** during howling tests!
- **800×480 Touchscreen UI (`notch_ui.c`, shared `dsp/common/fb_draw.h`)**:
  - Overlays **Pre-Notch (Input)** spectrum (amber) and **Post-Notch (Output)** spectrum (blue/cyan) across `0–10 kHz`, marking every locked notch slot with vertical dashed indicators and frequency tags.
  - Dual **DARK** and white print-ready **LIGHT** themes.

## Suggested Experiment

1. Connect a desktop speaker to the 3.5 mm output and set the gain low.
2. Turn suppression off (`NHS:OFF`), point the board microphones at the speaker, and raise the gain with `GAIN +` until one peak shoots up and the speaker howls. Moving the board, or a hand between microphone and speaker, changes the howling frequency.
3. Turn suppression on (`NHS:ON`). The peak is notched out; keep raising the gain and watch the next resonances being caught one by one, up to 6 slots.

## Controls

### Touchscreen (Bottom Bar)

| Button | Action |
| --- | --- |
| `NHS:ON` / `NHS:OFF` | Toggle automatic howling suppression (also blue **USER** button) |
| `CLEAR` | Clear all locked notch slots |
| `GAIN -` / `GAIN +` | Scale digital loop gain `×0.8` / `×1.25` |
| `Q:30` | Cycle notch `Q` (`20` → `30` → `60`) |
| `DARK` / `LIGHT` | Toggle dark LCD theme / white print-ready theme |

### Serial Console (`USART1` 115200 8N1)

`n` (toggle NHS), `c` (clear slots), `g`/`G` (loop gain `×0.8`/`×1.25`), `q` (cycle `Q`), `f` (freeze display), `t` (dark/light theme), `m` (mute speaker), `i` (input Auto/Mic/Line-In), `+`/`-` (output volume), `p` (status), `h` (help).

## Build & Flash

```bash
cmake --preset Release
cmake --build build/Release
STM32_Programmer_CLI -c port=SWD -w build/Release/ch04-iir-notch-disco.elf -v -rst
```

## Pixel-Exact Screenshots & Offline Audio Test (No Camera Needed)

```bash
# Built-in speech-bed + dual howling test (2850 Hz & 5140 Hz) -> white-background PNG + clean WAV
python3 tools/render_wav.py synth:howling ch04_nhs_light.png --theme light --q 30 --out-wav clean.wav

# Run the exact STM32 NHS engine on a real howling recording (e.g. howling.ogg)
python3 tools/render_wav.py howling.ogg ch04_real.png --theme light --start 10 --duration 4 --out-wav clean.wav

# Capture directly from a connected board over ST-LINK SWD
python3 ../common/dump_fb.py board_screenshot.png
```
