# Chapter 6: DFT/FFT Complexity Benchmarks & Dual-DAC Fourier Synthesis on NUCLEO-F767ZI

## Overview

Companion hardware lab for Chapter 6 (`dsp/ch06-fft-nucleo`, *DFT & FFT from a Linear Algebra Perspective*) on **NUCLEO-F767ZI** (`STM32F767ZIT6` @ 216 MHz), pairing **exact Cortex-M7 `DWT->CYCCNT` algorithm benchmarks** over UART with **zero-CPU dual-DAC oscilloscope waveforms** synthesized on-chip via 256-point inverse FFT:

1. **Benchmark 1 — $O(N^2)$ DFT vs. $O(N\log N)$ FFT & Real-FFT Packing (§6.4–6.5)**:
   - Measures exact Cortex-M7 cycles across $N \in \{16, 32, 64, 128, 256, 512, 1024, 2048\}$ for:
     - Direct $O(N^2)$ matrix-multiply DFT (precomputed twiddle LUT, no trig inside the loop)
     - Textbook ~35-line iterative Radix-2 Cooley–Tukey CFFT
     - CMSIS-DSP `arm_cfft_f32` (Radix-4/8 optimized complex FFT)
     - CMSIS-DSP `arm_rfft_fast_f32` (real-input FFT packed into an $N/2$-point complex FFT)
     - CMSIS-DSP `arm_rfft_q15` (16-bit fixed-point SIMD)
   - Reports exact speedup ratio and max numerical error relative to direct DFT.
2. **Benchmark 2 — Two Real FFTs in One Complex FFT (§6.4.4)**:
   - Packs two 256-point real vectors into $z[n] = x[n] + \mathrm{j}\,y[n]$, computes one `arm_cfft_f32(256)` + conjugate-symmetry unpack, and compares cycle count and error against two separate complex FFTs.
3. **Benchmark 3 — Direct FIR vs. OLA FFT Fast Convolution Crossover (§6.7)**:
   - Measures cycles/sample of `arm_fir_f32` vs. steady-state overlap-add (OLA) FFT convolution across $M \in \{16, 32, 64, 128, 256, 512\}$ taps (verifying `max |FIR - OLA|` numerical identity) to pinpoint the real Cortex-M7 breakeven crossover.
4. **7 Dual-DAC Oscilloscope Demos (`fs = 48,000 Hz`, `N = 256` → exact `187.500 Hz`, `5.333 ms/period`)**:
   - **Demo 1**: Square-wave Fourier partial sum (adjustable $K \in \{1, 2, 3, 5, 9, 15, 31\}$ odd harmonics) vs. ideal square wave (§6.2).
   - **Demo 2**: Gibbs overshoot with 16 odd harmonics (up to $31 f_0$) vs. ideal square wave (§6.2).
   - **Demo 3**: **Parseval & Phase** — 16-tone zero-phase multisine (high crest factor `CF = 5.66`) vs. **Schroeder-phase** multisine (identical $|X[k]|$ and identical RMS voltage, smooth low crest factor `CF ≈ 1.7`) (§6.3–6.4).
   - **Demo 4**: **Parseval & Phase** — 16-tone zero-phase vs. random-phase multisine (identical $|X[k]|$ and RMS).
   - **Demo 5**: Sawtooth-wave Fourier partial sum (adjustable $K$ harmonics) vs. ideal sawtooth (§6.2).
   - **Demo 6**: **DFT Circular Delay** — asymmetric pulse vs. exact $N/4$ circular shift computed purely by multiplying $X[k]$ by $\mathrm{e}^{-\mathrm{j}2\pi k (N/4)/N}$ in the frequency domain (§6.3.5).
   - **Demo 7**: **Circular vs. Linear Convolution** — unpadded 256-pt circular FFT convolution (tail wraps around to $n=0$) vs. zero-padded 512-pt linear FFT convolution (§6.6).

## Hardware & Wiring

- **Board**: **NUCLEO-F767ZI** (`STM32F767ZIT6`, Cortex-M7 @ 216 MHz, I-Cache ON)
- **Dual Simultaneous DC-Coupled 12-bit DAC** (`TIM6` @ `48 kHz`, circular 256-word DMA to `DAC->DHR12RD`, 1.65 V midpoint, $\pm 1.17\text{ V}$ full-scale range):
  - **`PA4`** (`DAC_OUT1`, Zio `D24` / `CN7` pin 17): **CH1**
  - **`PA5`** (`DAC_OUT2`, Zio `D13` / `CN7` pin 10): **CH2**
  - *Note*: `PA4` and `PA5` are 3.3 V-only analog pins (not 5 V tolerant).
- **Serial Console**: **USART3** via ST-LINK Virtual COM Port (`115200 8N1`). All 3 benchmarks run automatically on boot and can be re-run anytime without interrupting DAC playback.

## Build & Flash

```bash
cmake --preset Release
cmake --build --preset Release
STM32_Programmer_CLI -c port=SWD -w build/Release/ch06-fft-nucleo.elf -v -rst
```

## Controls (`USART3` 115200 8N1 & Blue USER Button)

| Input | Action |
| --- | --- |
| Blue **USER** button / `D` | Cycle the 7 dual-DAC oscilloscope demos |
| `1` – `7` | Jump directly to Demo 1 – 7 |
| `+` / `-` | Step harmonic count $K \in \{1, 2, 3, 5, 9, 15, 31\}$ in Demos 1 & 5 |
| `b` | Re-run Benchmark 1 (DFT vs. Radix-2 vs. CMSIS CFFT vs. RFFT f32/q15) |
| `d` | Re-run Benchmark 2 (Two 256-pt Real FFTs packed in One CFFT) |
| `o` | Re-run Benchmark 3 (Direct FIR vs. OLA FFT Convolution Crossover) |
| `a` | Re-run all 3 DWT cycle benchmarks |
| `p` / `h` | Print current waveform RMS/Peak/Crest-Factor stats / show help |

## Oscilloscope Tips

- Use **DC coupling**, **`500 mV/div`** (or `1 V/div`), **`1.00 ms/div`** (shows ~2 full `5.333 ms` periods across 10–12 divs), **Average 16×**, and **20 MHz BW limit**.
- For **Demo 3 (Zero-Phase vs. Schroeder-Phase)**, enable **AC RMS** and **Peak-to-Peak** measurements on both channels: both channels read the **exact same RMS voltage** (Parseval's theorem) while CH1 spikes more than 3× higher than CH2!

## Measured Performance

All benchmark buffers are in DTCM RAM. When the DFT input straddled the end of DTCM, the 2048-point naive DFT took 101,032,280 cycles instead of 58,794,126.

```
=== NUCLEO-F767ZI Chapter 6: DFT/FFT Benchmarks & Fourier Synthesis Lab ===
  CPU: Cortex-M7 @ 216 MHz | DAC: fs=48000 Hz, N=256 (f0=187.5 Hz, T=5.333 ms)
  PA4 (CN7 pin 17 / D24) : CH1 (DC-coupled 12-bit DAC)
  PA5 (CN7 pin 10 / D13) : CH2 (DC-coupled 12-bit DAC)

=== Benchmark 1: DFT vs FFT Complexity & Real-FFT Packing (Cortex-M7 @ 216 MHz) ===
   N | Naive DFT(cyc) | Radix2 C(cyc) | CMSIS CFFT | CMSIS RFFT | RFFT Q15 | DFT/RFFT | MaxErr
-----+----------------+---------------+------------+------------+----------+----------+---------
  16 |           3936 |          1178 |       1102 |        N/A |      N/A |     3.6x | 1.5e-08
  32 |          15009 |          2430 |       2574 |       1664 |     1778 |     9.0x | 1.5e-08
  64 |          58747 |          5233 |       5141 |       3632 |     4029 |    16.2x | 3.0e-08
 128 |         232134 |         11445 |      12917 |       7276 |     9303 |    31.9x | 4.5e-08
 256 |         923521 |         25024 |      29933 |      17237 |    20679 |    53.6x | 3.0e-08
 512 |        3682814 |         54382 |      54036 |      38491 |    46214 |    95.7x | 8.9e-08
1024 |       14709655 |        117850 |     130833 |      71098 |   100142 |   206.9x | 4.8e-08
2048 |       58794126 |        253774 |     295061 |     165200 |   220043 |   355.9x | 1.5e-07
Note: MaxErr = max(|Radix2 - DFT|) / N; N=16 RFFT N/A (CMSIS RFFT starts at N=32).

=== Benchmark 2: Two 256-pt Real FFTs in One Complex FFT (Section 6.4.4) ===
  2x arm_cfft_f32(256) : 61863 cycles
  1x packed + unpack   : 32886 cycles (1.88x faster, max err = 1.29e-08)

=== Benchmark 3: Direct FIR (arm_fir_f32) vs OLA FFT Convolution Crossover (Section 6.7) ===
  Taps M | OLA FFT N | Block L | Direct cyc/smp | OLA cyc/smp | Speedup | Max |FIR-OLA|
---------+-----------+---------+----------------+-------------+---------+--------------
      16 |       128 |     113 |           36.6 |       149.3 |   0.25x | 2.38e-07
      32 |       256 |     225 |           62.8 |       171.8 |   0.37x | 2.98e-07
      64 |       512 |     449 |          116.4 |       189.6 |   0.61x | 3.58e-07
     128 |       512 |     385 |          226.2 |       222.4 |   1.02x | 4.17e-07
     256 |      1024 |     769 |          442.3 |       206.3 |   2.14x | 5.36e-07
     512 |      2048 |    1537 |          874.2 |       236.0 |   3.70x | 8.34e-07
Note: Speedup > 1.0x means OLA FFT beats time-domain arm_fir_f32 on Cortex-M7.

Controls (USART3 115200 8N1 or Blue USER Button):
  USER / D : Cycle 7 dual-DAC oscilloscope demos (187.5 Hz, 5.333 ms/period)
  1 .. 7   : Jump directly to demo 1..7:
             1: Fourier Square Synthesis (adjustable K odd harmonics vs Ideal Square)
             2: Gibbs Corner Overshoot (16 odd harmonics up to 31*f0 vs Ideal Square)
             3: Parseval & Phase: Zero-Phase vs Schroeder-Phase 16-Tone (exact same |X| & RMS!)
             4: Parseval & Phase: Zero-Phase vs Random-Phase 16-Tone (exact same |X| & RMS!)
             5: Fourier Sawtooth Synthesis (adjustable K harmonics vs Ideal Sawtooth)
             6: DFT Circular Delay: Pulse x[n] vs Freq-Domain Phase-Ramp Shift (N/4)
             7: Convolution Theorem: Circular Wrap-Around vs Zero-Padded Linear Conv
  + / -    : Increase / decrease harmonic count K (1,2,3,5,9,15,31) in Demos 1 & 5
  b        : Run Benchmark 1 (DFT vs Radix-2 vs CMSIS CFFT vs RFFT f32/q15)
  d        : Run Benchmark 2 (Two 256-pt Real FFTs packed in One CFFT)
  o        : Run Benchmark 3 (Direct FIR vs OLA FFT Convolution Crossover)
  a        : Run ALL 3 Cortex-M7 DWT->CYCCNT benchmarks
  p        : Print current waveform status & RMS/Crest-Factor stats
  h / ?    : Show this help

[DEMO 1/7] Fourier Square Synthesis (adjustable K odd harmonics vs Ideal Square)
  Harmonics K = 5 (use '+' / '-' to adjust K = 1..31)
  CH1 (PA4): Square partial sum (K odd)         | RMS=0.893 V, Peak=1.077 V, CF=1.21 (1.6 dB)
  CH2 (PA5): Ideal 187.5 Hz Square              | RMS=0.911 V, Peak=0.911 V, CF=1.00 (0.0 dB)

```
