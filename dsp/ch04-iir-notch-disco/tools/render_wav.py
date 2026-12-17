#!/usr/bin/env python3
"""
Render a pixel-exact 800x480 STM32F769I-DISCO Ch4 IIR Notch & Howling Suppressor
screenshot (PNG) — and optionally export the notch-filtered 22.05 kHz WAV —
from any audio file (e.g. howling.ogg) or built-in 'synth:howling' test signal.

Examples:
  python3 render_wav.py synth:howling ch04_nhs_light.png --theme light --q 30 --out-wav clean.wav
  python3 render_wav.py howling.ogg ch04_real.png --theme light --start 10 --duration 4 --out-wav clean.wav
"""

import argparse
import math
import random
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
    save_f32_as_wav,
    slice_and_gain_f32,
    write_png_rgb,
)

TARGET_FS = 22050


def synthesize_howling(fs: int, dur_sec: float = 1.6) -> bytes:
    """Broadband speech-like background + 2 simultaneous narrowband howling tones (2850 & 5140 Hz)."""
    rng = random.Random(42)
    n = int(round(dur_sec * fs))
    # Simple 1-pole low-pass shaped noise (speech-like roll-off) + 2 howling peaks
    lp = 0.0
    samples = []
    for i in range(n):
        t = i / fs
        white = rng.uniform(-1.0, 1.0)
        lp = 0.72 * lp + 0.28 * white
        voice_bed = 0.09 * lp + 0.04 * math.sin(2.0 * math.pi * 220.0 * t) + 0.03 * math.sin(2.0 * math.pi * 440.0 * t)
        howl1 = 0.36 * math.sin(2.0 * math.pi * 2850.0 * t)
        howl2 = 0.28 * math.sin(2.0 * math.pi * 5140.0 * t) if t > 0.35 else 0.0
        samples.append(max(-0.99, min(0.99, voice_bed + howl1 + howl2)))
    return struct.pack(f"<{n}f", *samples)


def main() -> int:
    ap = argparse.ArgumentParser(description="Render STM32F769I-DISCO Ch4 Howling Suppressor PNG/WAV")
    ap.add_argument("input_audio", help="Input .wav/.flac/.ogg/.mp3 path, or 'synth:howling'")
    ap.add_argument("output_png", type=Path, help="Output 800x480 PNG screenshot path")
    ap.add_argument("--theme", choices=["light", "dark"], default="light",
                    help="UI theme: light (white print-ready) or dark (default: light)")
    ap.add_argument("--bypass", action="store_true", help="Disable NHS (show raw howling)")
    ap.add_argument("--gain", type=float, default=1.0, help="Digital loop gain (default: 1.0)")
    ap.add_argument("--q", type=float, default=30.0, help="Notch Q factor (default: 30)")
    ap.add_argument("--input", dest="input_badge", choices=["line", "mic"], default="mic",
                    help="Input badge label (default: mic)")
    ap.add_argument("--frozen", action="store_true", help="Show FROZEN badge")
    ap.add_argument("--start", type=float, default=0.0, help="Start offset in seconds")
    ap.add_argument("--duration", type=float, default=None, help="Duration in seconds")
    ap.add_argument("--gain-db", type=float, default=0.0, help="Optional input gain in dB")
    ap.add_argument("--out-wav", type=Path, default=None, help="Optional filtered 22.05 kHz WAV output")
    args = ap.parse_args()

    sim_bin = compile_host_sim(
        "ch04_notch_sim_host",
        sources=[
            TOOLS_DIR / "sim_host.c",
            PROJ_DIR / "Core" / "Src" / "notch_engine.c",
            PROJ_DIR / "Core" / "Src" / "notch_ui.c",
            FONTS_DIR / "font12.c",
            FONTS_DIR / "font16.c",
            FONTS_DIR / "font20.c",
        ],
        include_dirs=[PROJ_DIR / "Core" / "Inc", COMMON_DIR, FONTS_DIR],
        headers=[
            PROJ_DIR / "Core" / "Inc" / "notch_engine.h",
            PROJ_DIR / "Core" / "Inc" / "notch_ui.h",
            COMMON_DIR / "fb_draw.h",
            COMMON_DIR / "host_rfft.h",
            FONTS_DIR / "fonts.h",
        ],
    )

    if args.input_audio == "synth:howling":
        raw_f32 = synthesize_howling(TARGET_FS)
        raw_f32, dur = slice_and_gain_f32(raw_f32, TARGET_FS, args.start, args.duration, args.gain_db)
    else:
        raw_f32 = load_audio_mono_f32(Path(args.input_audio), TARGET_FS)
        raw_f32, dur = slice_and_gain_f32(raw_f32, TARGET_FS, args.start, args.duration, args.gain_db)

    with tempfile.TemporaryDirectory() as td:
        td_path = Path(td)
        in_f32 = td_path / "in.f32"
        fb_bin = td_path / "fb.bin"
        out_f32 = td_path / "out.f32"
        in_f32.write_bytes(raw_f32)

        cmd = [
            str(sim_bin),
            "--in", str(in_f32),
            "--out", str(fb_bin),
            "--theme", args.theme,
            "--gain", str(args.gain),
            "--q", str(args.q),
            "--input", args.input_badge,
            "--fs", str(TARGET_FS),
        ]
        if args.bypass:
            cmd.append("--bypass")
        if args.frozen:
            cmd.append("--frozen")
        if args.out_wav is not None:
            cmd.extend(["--out-f32", str(out_f32)])

        subprocess.run(cmd, check=True)
        rgb = argb8888_le_to_rgb(fb_bin.read_bytes())
        write_png_rgb(args.output_png, WIDTH, HEIGHT, rgb)
        if args.out_wav is not None:
            save_f32_as_wav(out_f32, args.out_wav, TARGET_FS)

    print(f"Rendered {args.output_png} ({WIDTH}x{HEIGHT}, theme={args.theme}, Q={args.q:g}, audio={dur:.2f}s)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
