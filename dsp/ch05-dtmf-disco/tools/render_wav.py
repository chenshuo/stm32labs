#!/usr/bin/env python3
"""
Render a pixel-exact 800x480 STM32F769I-DISCO Ch5 DTMF Goertzel Decoder PNG
from any .wav/.flac/.ogg audio recording OR a synthesized digit sequence.

Examples:
  python3 render_wav.py synth:0123456789*# ch05_dtmf_light.png --theme light
  python3 render_wav.py dial.wav ch05_dial.png --theme light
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

TARGET_FS = 8000

DTMF_MAP = {
    "1": (697, 1209), "2": (697, 1336), "3": (697, 1477),
    "4": (770, 1209), "5": (770, 1336), "6": (770, 1477),
    "7": (852, 1209), "8": (852, 1336), "9": (852, 1477),
    "*": (941, 1209), "0": (941, 1336), "#": (941, 1477),
}


def synthesize_dtmf(digits: str, fs: int) -> bytes:
    samples = []
    tone_n = int(round(0.11 * fs))
    gap_n = int(round(0.07 * fs))
    valid = [c for c in digits if c in DTMF_MAP]
    for idx, ch in enumerate(valid):
        f_lo, f_hi = DTMF_MAP[ch]
        for i in range(tone_n):
            t = i / fs
            samples.append(0.32 * math.sin(2.0 * math.pi * f_lo * t)
                           + 0.35 * math.sin(2.0 * math.pi * f_hi * t))
        # Omit trailing silence on the last key so its two active bars stay lit in the screenshot
        if idx + 1 < len(valid):
            samples.extend([0.0] * gap_n)
    return struct.pack(f"<{len(samples)}f", *samples)


def main() -> int:
    ap = argparse.ArgumentParser(description="Render STM32F769I-DISCO Ch5 DTMF Decoder PNG")
    ap.add_argument("input_audio", help="Input .wav/.flac/.ogg path, or 'synth:0123456789*#'")
    ap.add_argument("output_png", type=Path, help="Output 800x480 PNG path")
    ap.add_argument("--theme", choices=["light", "dark"], default="light",
                    help="UI theme: light (white print-ready) or dark (default: light)")
    ap.add_argument("--no-harm", action="store_true", help="Disable 2nd-harmonic guard")
    ap.add_argument("--input", dest="input_badge", choices=["line", "mic"], default="line",
                    help="Input source badge (default: line)")
    ap.add_argument("--start", type=float, default=0.0, help="Start offset in seconds")
    ap.add_argument("--duration", type=float, default=None, help="Duration in seconds")
    ap.add_argument("--gain-db", type=float, default=0.0, help="Optional input gain in dB")
    args = ap.parse_args()

    sim_bin = compile_host_sim(
        "ch05_dtmf_sim_host",
        sources=[
            TOOLS_DIR / "sim_host.c",
            PROJ_DIR / "Core" / "Src" / "dtmf_decoder.c",
            PROJ_DIR / "Core" / "Src" / "dtmf_ui.c",
            FONTS_DIR / "font12.c",
            FONTS_DIR / "font16.c",
            FONTS_DIR / "font20.c",
            FONTS_DIR / "font24.c",
        ],
        include_dirs=[PROJ_DIR / "Core" / "Inc", COMMON_DIR, FONTS_DIR],
        headers=[
            PROJ_DIR / "Core" / "Inc" / "dtmf_decoder.h",
            PROJ_DIR / "Core" / "Inc" / "dtmf_ui.h",
            COMMON_DIR / "fb_draw.h",
            FONTS_DIR / "fonts.h",
        ],
    )

    if args.input_audio.startswith("synth:"):
        raw_f32 = synthesize_dtmf(args.input_audio[len("synth:") :], TARGET_FS)
        raw_f32, dur = slice_and_gain_f32(raw_f32, TARGET_FS, args.start, args.duration, args.gain_db)
    else:
        raw_f32 = load_audio_mono_f32(Path(args.input_audio), TARGET_FS)
        raw_f32, dur = slice_and_gain_f32(raw_f32, TARGET_FS, args.start, args.duration, args.gain_db)

    with tempfile.TemporaryDirectory() as td:
        td_path = Path(td)
        in_f32 = td_path / "in.f32"
        fb_bin = td_path / "fb.bin"
        in_f32.write_bytes(raw_f32)
        cmd = [str(sim_bin), "--in", str(in_f32), "--out", str(fb_bin),
               "--theme", args.theme, "--input", args.input_badge]
        if args.no_harm:
            cmd.append("--no-harm")
        subprocess.run(cmd, check=True)
        rgb = argb8888_le_to_rgb(fb_bin.read_bytes())
        write_png_rgb(args.output_png, WIDTH, HEIGHT, rgb)

    print(f"Rendered {args.output_png} ({WIDTH}x{HEIGHT}, theme={args.theme}, audio={dur:.2f}s)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
