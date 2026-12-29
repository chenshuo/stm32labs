# Chapter 4: Real-Time IIR Notch & Automatic Howling Suppressor on STM32F769I-DISCO

Real-time **22.05 kHz** low-latency (`BLOCK_SIZE = 128`, `5.80 ms`) cascaded IIR notch filter & **Notch-Filter-Based Howling Suppression (NHS)** lab on **STM32F769I-DISCO**, matching Chapter 4 (`Sec. 4.2` 5-coefficient IIR notch & `Sec. 4.3.2` closed-loop microphone howling suppression).

## Features

- **Cascaded 5-Coefficient IIR Notch Bank (`notch_engine.c`)**:
  - Up to **6 cascaded 2nd-order DF2T notch slots** designed online via Chapter 4 eq. (`eq:notch`, matching `scipy.signal.iirnotch`), with selectable quality factor **`Q = 20 / 30 / 60`** (default `Q = 30`).
- **Real-Time 512-pt FFT Howling Detector**:
  - Evaluates narrowband peak prominence (`> 15 dB` over local background floor, `> -45 dBFS`, `> 6 dB` narrowband shoulder, `>= 6` consecutive frames ~ `70 ms` persistence) on the post-notch spectrum (`300-9500 Hz`), refines $f_0$ via 3-point parabolic dB interpolation, and deploys a notch slot automatically about 0.1 s after the peak appears.
  - The FFT (Hann window) runs every 2 blocks (`11.6 ms`). Detection pauses for 8 frames (`~93 ms`) after a notch is inserted so the loop can settle, and a new peak within `+/-45 Hz` of an existing notch is merged into that slot.
- **Safety Output Stage**:
  - Adjustable digital loop gain (`0.1x-16.0x`), soft limiter (`tanhf`), and 16-bit saturation (`__SSAT`).
  - **Safety Warning**: Connect a desktop speaker to 3.5 mm Line-Out for closed-loop acoustic feedback experiments - **do NOT wear in-ear headphones** during howling tests!
- **800x480 Touchscreen UI (`notch_ui.c`, shared `dsp/common/fb_draw.h`)**:
  - Overlays **Pre-Notch (Peak)** spectrum (amber, default 3 s peak-hold + `4 dB/s` slow decay so closed-loop howling spikes remain visible for easy freezing/capture even after the notch extinguishes them) and live **Post-Notch (Out)** spectrum (blue/cyan) across `0-10 kHz`, marking every locked notch slot with vertical dashed indicators and frequency tags.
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
| `CLEAR` | Clear all locked notch slots and reset Pre-Notch peak hold |
| `GAIN -` / `GAIN +` | Scale digital loop gain `x0.8` / `x1.25` |
| `Q:30` | Cycle notch `Q` (`20` -> `30` -> `60`) |
| `DARK` / `LIGHT` | Toggle dark LCD theme / white print-ready theme |

### Serial Console (`USART1` 115200 8N1)

`n` (toggle NHS), `c` (clear slots & peak hold), `g`/`G` (loop gain `x0.8`/`x1.25`), `q` (cycle `Q`), `k` (cycle Pre-Notch peak hold: `HOLD 3s` / `INF HOLD` / `INSTANT`), `f` (freeze display), `t` (dark/light theme), `m` (mute speaker), `i` (input Auto/Mic/Line-In), `+`/`-` (output volume), `p` (status), `h` (help).

## Build & Flash

```bash
cmake --preset Release
cmake --build --preset Release
STM32_Programmer_CLI -c port=SWD -w build/Release/ch04-iir-notch-disco.elf -v -rst
```

## Measured Performance

Measured on **STM32F769NIH6 @ 216 MHz** (`I-Cache ON`, `D-Cache OFF`, `arm-none-eabi-gcc -mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard`, `Core/Src/*.c` and `CMSISDSP` compiled with `-O2`, DSP buffers in zero-wait-state DTCM-RAM, `fs = 22,050 Hz`, `BLOCK_SIZE = 128` = `5.80 ms` = `1,253,878 cycles/block` budget). Boot benchmarks run automatically over 8 consecutive blocks (4 odd filter-only + 4 even filter + dual 512-pt FFT + NHS blocks) with interrupts disabled via `DWT->CYCCNT`.

| Configuration | Filter-Only Blk (cyc) | FFT+NHS Blk (cyc) | Avg / Blk (cyc) | Avg CPU % |
| --- | ---: | ---: | ---: | ---: |
| `NHS OFF (0 slots)` | 1,382 | 232,791 | 117,087 | 9.3% |
| `NHS ON  (0 slots)` | 5,501 | 241,061 | 123,281 | 9.8% |
| `NHS ON  (3 slots)` | 16,865 | 252,509 | 134,687 | 10.7% |
| `NHS ON  (6 slots)` | 21,615 | 256,408 | 139,011 | 11.1% |

Key observations:

- **Tiny IIR notch cost**: All 6 cascaded DF2T notch biquads combined take only `21,615 cycles` (`100.1 us`, `1.7%` CPU) per 128-sample block.
- **FFT dominates compute**: ~90% of DSP compute comes from the dual 512-pt FFT + `log10f()` spectrum/howling detector run every 2 blocks (~235k cycles); even with all 6 slots active, average CPU is `11.1%` and the worst-case even block takes `1.19 ms` (`20.4%` of the `5.80 ms` budget).
- **Live runtime & zero steady-state overruns**: Adding DC blocking, 16-bit conversion, and the `tanhf()` soft limiter (~45k cycles/block) puts live odd/even blocks at ~`4.1%` / `22.1%` (~`13.1%` avg CPU). Steady-state audio holds `ovr=0` (in the raw log below, `ovr` stepped `+2` once on the `[THEME] LIGHT` full-screen redraw and stayed flat afterward).

<details>
<summary>Raw serial output (<code>USART1 115200 8N1</code>)</summary>

```text
=== STM32F769I-DISCO Chapter 4: Real-Time IIR Notch & Howling Suppressor ===
fs=22050 Hz, B=128 (5.80 ms), 6 cascaded DF2T notch slots + 512-pt FFT NHS
WARNING: Connect desktop speaker to 3.5 mm OUT for closed-loop test; DO NOT wear in-ear headphones!

=== Chapter 4 IIR Notch + 512-pt FFT NHS Benchmark (@ 216 MHz, -O2, DTCM) ===
fs=22050 Hz, B=128 (5.80 ms = 1253878 cyc/blk), 8-blk avg (4 odd + 4 even FFT)
  NHS OFF (0 slots) : filt= 1382 fft_blk=232791 avg=117087 ( 9.3%)
  NHS ON  (0 slots) : filt= 5501 fft_blk=241061 avg=123281 ( 9.8%)
  NHS ON  (3 slots) : filt=16865 fft_blk=252509 avg=134687 (10.7%)
  NHS ON  (6 slots) : filt=21615 fft_blk=256408 avg=139011 (11.1%)
============================================================================

Controls (USART1 115200 8N1, touchscreen, or blue USER button):
  n   : Toggle automatic howling suppression NHS ON/OFF (also blue USER button)
  c   : Clear all locked notch slots
  g/G : Decrease / Increase digital loop gain x0.8 / x1.25
  q   : Cycle notch Q factor (20 / 30 / 60)
  f   : Freeze / resume spectrum display
  t   : Toggle color theme (DARK / white print-ready LIGHT)
  m   : Mute / unmute speaker output
  i   : Cycle input source (Auto / Mic / Line-In)
  +/- : Output volume +/- 5 (current: 50)
  p   : Print status & locked notch frequencies
  h   : Show this help

[NHS] ON slots=0/6 Q=30 g=1.00x in=MIC v=50 cyc=277694 (22.14%) pk=0% ovr=0
[THEME] LIGHT
[NHS] ON slots=0/6 Q=30 g=1.00x in=MIC v=50 cyc=51090 (4.07%) pk=0% ovr=2
[NHS] ON slots=0/6 Q=30 g=1.00x in=MIC v=50 cyc=278351 (22.19%) pk=0% ovr=2
[NHS] ON slots=0/6 Q=30 g=1.00x in=MIC v=50 cyc=51138 (4.07%) pk=0% ovr=2
[NHS] ON slots=0/6 Q=30 g=1.00x in=MIC v=50 cyc=50941 (4.06%) pk=0% ovr=2
[NHS] ON slots=0/6 Q=30 g=1.00x in=MIC v=50 cyc=277627 (22.14%) pk=0% ovr=2
[NHS] ON slots=0/6 Q=30 g=1.00x in=MIC v=50 cyc=51121 (4.07%) pk=0% ovr=2
[NHS] ON slots=0/6 Q=30 g=1.00x in=MIC v=50 cyc=276770 (22.07%) pk=0% ovr=2
[NHS] ON slots=0/6 Q=30 g=1.00x in=MIC v=50 cyc=280980 (22.40%) pk=0% ovr=2
[NHS] ON slots=0/6 Q=30 g=1.00x in=MIC v=50 cyc=51078 (4.07%) pk=0% ovr=2
[NHS] ON slots=0/6 Q=30 g=1.00x in=MIC v=50 cyc=50770 (4.04%) pk=0% ovr=2
[NHS] ON slots=0/6 Q=30 g=1.00x in=MIC v=50 cyc=277313 (22.11%) pk=0% ovr=2
```

</details>

## Live Board Screenshot

Captured directly from the STM32F769I-DISCO SDRAM framebuffer over ST-LINK SWD (`python3 ../common/dump_fb.py`) during a live closed-loop microphone-to-speaker howling test (`IN:MIC`, `NHS:ON`, `Q=30`). The amber `Pre-Notch (Peak)` trace holds the ~0 dBFS acoustic resonance near `1.38 kHz` (plus its `4.1 kHz` 3rd harmonic) while three automatically locked notch slots (`1376 Hz`, `1420 Hz`, `1326 Hz`) drive the live blue `Post-Notch (Out)` spectrum below `-75 dBFS`:

![Live STM32F769I-DISCO closed-loop howling suppression](ch04-notch-howling-lcd.png)

## Pixel-Exact Screenshots & Offline Audio Test (No Camera Needed)

```bash
# Built-in speech-bed + dual howling test (2850 Hz & 5140 Hz) -> white-background PNG + clean WAV
python3 tools/render_wav.py synth:howling ch04_nhs_light.png --theme light --q 30 --out-wav clean.wav

# Run the exact STM32 NHS engine on a real howling recording (e.g. howling.ogg)
python3 tools/render_wav.py howling.ogg ch04_real.png --theme light --start 10 --duration 4 --out-wav clean.wav

# Capture directly from a connected board over ST-LINK SWD
python3 ../common/dump_fb.py board_screenshot.png
```
