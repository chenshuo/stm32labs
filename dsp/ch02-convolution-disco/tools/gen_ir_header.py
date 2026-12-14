#!/usr/bin/env python3
"""Precompute uniformly partitioned FFT spectra (CMSIS-DSP arm_rfft_fast_f32 packed format)
from an impulse response audio file (.flac / .wav) into a C header for STM32F769I-DISCO.

Usage:
    python3 tools/gen_ir_header.py \
        data/middle_tunnel_1way_mono.flac \
        Core/Inc/ir_tunnel.h --name ir_tunnel --sr 22050 --block 512 --max-sec 2.5
    python3 tools/gen_ir_header.py \
        data/ir_row_1l_sl_centre_ch2.flac \
        Core/Inc/ir_hall.h --name ir_hall --sr 22050 --block 512 --max-sec 2.5
"""
import argparse
import os
import numpy as np
import librosa


def pack_cmsis_rfft(X):
    """Pack numpy rfft output (length N/2 + 1 complex) into CMSIS-DSP arm_rfft_fast_f32 format (length N float32)."""
    N = (len(X) - 1) * 2
    out = np.empty(N, dtype=np.float32)
    out[0] = X[0].real          # DC
    out[1] = X[-1].real         # Nyquist
    out[2::2] = X[1:-1].real
    out[3::2] = X[1:-1].imag
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("input", help="Input IR audio file (.flac/.wav)")
    ap.add_argument("output", help="Output C header path")
    ap.add_argument("--name", default="ir_tunnel", help="C symbol prefix")
    ap.add_argument("--sr", type=int, default=22050, help="Target sample rate (Hz)")
    ap.add_argument("--block", type=int, default=512, help="UPOLA block size B (FFT size = 2*B)")
    ap.add_argument("--max-sec", type=float, default=2.5, help="Max IR duration (seconds)")
    args = ap.parse_args()

    h, sr = librosa.load(args.input, sr=args.sr, mono=True)
    orig_dur = len(h) / sr

    # Trim leading silence before the direct-sound arrival (keep 16 samples pre-peak)
    peak_idx = int(np.argmax(np.abs(h)))
    start = max(0, peak_idx - 16)
    h = h[start:]

    # Truncate to max_sec and apply a gentle 50 ms fade-out at the tail
    max_len = int(round(args.max_sec * sr))
    if len(h) > max_len:
        h = h[:max_len]
        fade_len = min(int(0.05 * sr), len(h) // 4)
        fade = np.linspace(1.0, 0.0, fade_len, dtype=np.float32)
        h[-fade_len:] *= fade

    # Normalize to unit energy (RMS gain = 1.0 for uncorrelated broadband speech)
    energy = float(np.sqrt(np.sum(h.astype(np.float64) ** 2)))
    if energy > 0:
        h = (h / energy).astype(np.float32)

    B = args.block
    N = 2 * B
    n_parts = int(np.ceil(len(h) / B))
    h_pad = np.zeros(n_parts * B, dtype=np.float32)
    h_pad[:len(h)] = h

    parts = np.empty((n_parts, N), dtype=np.float32)
    for p in range(n_parts):
        seg = np.zeros(N, dtype=np.float32)
        seg[:B] = h_pad[p * B : (p + 1) * B]
        X = np.fft.rfft(seg)
        parts[p] = pack_cmsis_rfft(X)

    guard = args.name.upper() + "_H"
    os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
    with open(args.output, "w") as f:
        f.write(f"/* Auto-generated from {os.path.basename(args.input)} */\n")
        f.write(f"/* sr={sr} Hz, B={B}, N={N}, partitions={n_parts}, dur={len(h)/sr:.2f}s (orig {orig_dur:.2f}s) */\n")
        f.write(f"#ifndef {guard}\n#define {guard}\n\n")
        f.write(f"#define {args.name.upper()}_PARTS {n_parts}U\n")
        f.write(f"#define {args.name.upper()}_BLOCK {B}U\n")
        f.write(f"#define {args.name.upper()}_FFT   {N}U\n\n")
        f.write(f"static const float {args.name}_fd[{n_parts}][{N}] = {{\n")
        for p in range(n_parts):
            f.write("  {\n")
            row = parts[p]
            for i in range(0, N, 8):
                vals = ", ".join(f"{v:.7e}f" for v in row[i : i + 8])
                f.write(f"    {vals},\n")
            f.write("  },\n")
        f.write("};\n\n")
        f.write(f"#endif /* {guard} */\n")

    size_kb = parts.nbytes / 1024.0
    print(f"Generated {args.output}: {n_parts} partitions x {N} floats = {size_kb:.1f} KB "
          f"(dur={len(h)/sr:.2f}s @ {sr} Hz, trimmed {start} leading samples)")


if __name__ == "__main__":
    main()
