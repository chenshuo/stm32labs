#!/usr/bin/env python3
"""
Render a pixel-exact 800x480 STM32F769I-DISCO Ch6 FFT Analyzer screenshot (PNG)
from any .wav / .flac / .mp3 file (or built-in synthetic test tone) on Linux/macOS.

Compiles and runs the exact same C DSP (fft_analyzer.c), framebuffer UI (fft_ui.c),
shared drawing primitives (dsp/common/fb_draw.h), and ST sFONT bitmaps used on
the STM32 board, supporting both:
  --theme light   White-background, high-contrast print-ready palette (for textbooks)
  --theme dark    Dark-slate palette (default LCD look)

Examples:
  python3 render_wav.py poem.flac ch06_light.png --theme light --fft 2048 --start 0.5 --duration 1.2
  python3 render_wav.py guitar.wav ch06_log.png --theme light --scale log --peak hold
  python3 render_wav.py synth:440 ch06_rect_vs_hann.png --theme light --win rect --fft 1024
  python3 render_wav.py synth:square:440 ch06_thd.png --theme light --win hann --fft 2048
"""

import argparse
import math
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

TOOLS_DIR = Path(__file__).resolve().parent
PROJ_DIR = TOOLS_DIR.parent
COMMON_DIR = PROJ_DIR.parent / "common"
FONTS_DIR = PROJ_DIR.parent.parent / "bsp" / "Fonts"

sys.path.insert(0, str(COMMON_DIR))
from disco_fb import (
    HEIGHT,
    WIDTH,
    argb8888_le_to_rgb,
    compile_host_sim,
    load_audio_mono_f32,
    slice_and_gain_f32,
    write_png_rgb,
)

TARGET_FS = 48000


def synthesize_f32(spec: str, fs: int, duration_sec: float) -> bytes:
    """Synthesize a test signal from 'synth:440', 'synth:440+1000', or 'synth:square:440'."""
    body = spec[len("synth:") :]
    mode = "sine"
    if body.startswith("square:"):
        mode = "square"
        body = body[len("square:") :]
    elif body.startswith("saw:"):
        mode = "saw"
        body = body[len("saw:") :]
    freqs = [float(x) for x in body.split("+") if x]
    n = max(4096, int(round(duration_sec * fs)))
    amp = 0.5 / max(len(freqs), 1)
    samples = []
    for i in range(n):
        t = i / fs
        v = 0.0
        for f in freqs:
            phase = (f * t) % 1.0
            if mode == "square":
                v += amp if phase < 0.5 else -amp
            elif mode == "saw":
                v += amp * (2.0 * phase - 1.0)
            else:
                v += amp * math.sin(2.0 * math.pi * f * t)
        samples.append(v)
    return struct.pack(f"<{n}f", *samples)


def main() -> int:
    ap = argparse.ArgumentParser(description="Render STM32F769I-DISCO Ch6 FFT Analyzer PNG from audio")
    ap.add_argument("input_audio", help="Input .wav/.flac/.mp3 path, or 'synth:440' / 'synth:square:440'")
    ap.add_argument("output_png", type=Path, help="Output 800x480 PNG screenshot path")
    ap.add_argument("--theme", choices=["light", "dark"], default="light",
                    help="UI theme: light (white print-ready) or dark (default: light)")
    ap.add_argument("--fft", type=int, choices=[512, 1024, 2048, 4096], default=1024,
                    help="FFT size N (default: 1024)")
    ap.add_argument("--win", choices=["rect", "hann", "hamm"], default="hann",
                    help="Window function (default: hann)")
    ap.add_argument("--scale", choices=["lin", "log"], default="lin",
                    help="Frequency axis scale (default: lin)")
    ap.add_argument("--peak", choices=["decay", "hold", "off"], default="decay",
                    help="Peak envelope mode (default: decay)")
    ap.add_argument("--input", dest="input_badge", choices=["line", "mic"], default="line",
                    help="Input source badge shown on top bar (default: line)")
    ap.add_argument("--frozen", action="store_true", help="Show FROZEN badge instead of LIVE")
    ap.add_argument("--start", type=float, default=0.0, help="Start offset in seconds (default: 0)")
    ap.add_argument("--duration", type=float, default=None, help="Duration in seconds (default: full clip / 0.5s for synth)")
    ap.add_argument("--gain-db", type=float, default=0.0, help="Optional input gain in dB (default: 0)")
    args = ap.parse_args()

    sim_bin = compile_host_sim(
        "ch06_sim_host",
        sources=[
            TOOLS_DIR / "sim_host.c",
            PROJ_DIR / "Core" / "Src" / "fft_analyzer.c",
            PROJ_DIR / "Core" / "Src" / "fft_ui.c",
            FONTS_DIR / "font12.c",
            FONTS_DIR / "font16.c",
            FONTS_DIR / "font20.c",
        ],
        include_dirs=[PROJ_DIR / "Core" / "Inc", COMMON_DIR, FONTS_DIR],
        headers=[
            PROJ_DIR / "Core" / "Inc" / "fft_analyzer.h",
            PROJ_DIR / "Core" / "Inc" / "fft_ui.h",
            COMMON_DIR / "fb_draw.h",
            COMMON_DIR / "host_rfft.h",
            FONTS_DIR / "fonts.h",
        ],
    )

    if args.input_audio.startswith("synth:"):
        dur_req = 0.5 if args.duration is None else args.duration
        raw_f32 = synthesize_f32(args.input_audio, TARGET_FS, dur_req)
        raw_f32, dur = slice_and_gain_f32(raw_f32, TARGET_FS, 0.0, None, args.gain_db)
    else:
        raw_f32 = load_audio_mono_f32(Path(args.input_audio), TARGET_FS)
        raw_f32, dur = slice_and_gain_f32(raw_f32, TARGET_FS, args.start, args.duration, args.gain_db)

    with tempfile.TemporaryDirectory() as td:
        td_path = Path(td)
        in_f32 = td_path / "in.f32"
        fb_bin = td_path / "fb.bin"
        in_f32.write_bytes(raw_f32)

        cmd = [
            str(sim_bin),
            "--in", str(in_f32),
            "--out", str(fb_bin),
            "--theme", args.theme,
            "--fft", str(args.fft),
            "--win", args.win,
            "--scale", args.scale,
            "--peak", args.peak,
            "--input", args.input_badge,
            "--fs", str(TARGET_FS),
        ]
        if args.frozen:
            cmd.append("--frozen")

        subprocess.run(cmd, check=True)
        rgb = argb8888_le_to_rgb(fb_bin.read_bytes())
        write_png_rgb(args.output_png, WIDTH, HEIGHT, rgb)

    print(f"Rendered {args.output_png} ({WIDTH}x{HEIGHT}, theme={args.theme}, N={args.fft}, "
          f"win={args.win}, scale={args.scale}, peak={args.peak}, audio={dur:.2f}s)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
