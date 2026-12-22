#!/usr/bin/env python3
"""
Render a pixel-exact 800x480 STM32F769I-DISCO Ch8 Sampling, Aliasing &
Quantization screenshot (PNG) — and optionally export processed 48 kHz WAV —
from any .wav/.flac/.mp3 file or built-in test signal.

Examples:
  # 8A Physical Aliasing at f_in = 6.0 kHz (folds to 2.0 kHz @ fs = 8 kHz)
  python3 render_wav.py synth:alias ch08_alias_6k.png --mode alias --freq 6000 --theme light

  # 8B 4-bit truncation vs TPDF dither vs 1st-order noise shaping on a -16 dBFS 1 kHz sine
  python3 render_wav.py synth:1000 ch08_quant.png  --mode quant  --bits 4 --theme light
  python3 render_wav.py synth:1000 ch08_dither.png --mode dither --bits 4 --theme light
  python3 render_wav.py synth:1000 ch08_nshape.png --mode nshape --bits 4 --theme light

  # 8B (-1)^m "alien speech" spectral inversion on a real voice file
  python3 render_wav.py voice.wav ch08_invert.png --mode invert --out-wav voice_alien.wav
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
    save_f32_as_wav,
    slice_and_gain_f32,
    write_png_rgb,
)

TARGET_FS = 48000


def synthesize_f32(spec: str, fs: int) -> bytes:
    """Synthesize 'synth:<hz>' (e.g. synth:1000 at -14 dBFS for dramatic 4-bit quantizer demos)."""
    body = spec[len("synth:") :]
    if body == "alias":
        return b""
    f0 = float(body)
    amp = 0.22  # ~-13 dBFS: spans only ~3.3 quantization steps in 4-bit -> textbook spurs vs dither/shaping
    n = int(round(1.5 * fs))
    samples = [amp * math.sin(2.0 * math.pi * f0 * i / fs) for i in range(n)]
    return struct.pack(f"<{n}f", *samples)


def main() -> int:
    ap = argparse.ArgumentParser(
        description="Render STM32F769I-DISCO Ch8 Sampling, Aliasing & Quantization PNG/WAV"
    )
    ap.add_argument(
        "input_audio",
        help="Input .wav/.flac/.mp3 path, 'synth:alias' (for 8A), or 'synth:<hz>' (e.g. synth:1000)",
    )
    ap.add_argument("output_png", type=Path, help="Output 800x480 PNG screenshot path")
    ap.add_argument(
        "--mode",
        choices=["alias", "invert", "quant", "dither", "nshape"],
        default="alias",
        help="Operating mode (default: alias)",
    )
    ap.add_argument(
        "--freq",
        type=float,
        default=6000.0,
        help="8A DAC input frequency in Hz (500..11500, default: 6000)",
    )
    ap.add_argument(
        "--bits",
        type=int,
        choices=[4, 5, 6],
        default=4,
        help="8B quantizer word length in bits (default: 4)",
    )
    ap.add_argument(
        "--theme",
        choices=["light", "dark"],
        default="light",
        help="UI theme: light (white print-ready) or dark (default: light)",
    )
    ap.add_argument(
        "--input",
        dest="input_badge",
        choices=["line", "mic"],
        default="line",
        help="Input source badge for 8B modes (default: line)",
    )
    ap.add_argument("--frozen", action="store_true", help="Show FROZEN badge")
    ap.add_argument("--start", type=float, default=0.0, help="Start offset in seconds (default: 0)")
    ap.add_argument("--duration", type=float, default=None, help="Duration in seconds (default: full clip)")
    ap.add_argument("--gain-db", type=float, default=0.0, help="Optional input gain in dB (default: 0)")
    ap.add_argument("--out-wav", type=Path, default=None, help="Optional path to save processed 48 kHz WAV")
    args = ap.parse_args()

    sim_bin = compile_host_sim(
        "ch08_sim_host",
        sources=[
            TOOLS_DIR / "sim_host.c",
            PROJ_DIR / "Core" / "Src" / "samp_engine.c",
            PROJ_DIR / "Core" / "Src" / "samp_ui.c",
            FONTS_DIR / "font12.c",
            FONTS_DIR / "font16.c",
            FONTS_DIR / "font20.c",
        ],
        include_dirs=[PROJ_DIR / "Core" / "Inc", COMMON_DIR, FONTS_DIR],
        headers=[
            PROJ_DIR / "Core" / "Inc" / "samp_engine.h",
            PROJ_DIR / "Core" / "Inc" / "samp_ui.h",
            COMMON_DIR / "fb_draw.h",
            COMMON_DIR / "host_rfft.h",
            FONTS_DIR / "fonts.h",
        ],
    )

    dur = 0.0
    raw_f32 = b""
    if args.mode != "alias":
        if args.input_audio.startswith("synth:"):
            raw_f32 = synthesize_f32(args.input_audio, TARGET_FS)
        else:
            raw_f32 = load_audio_mono_f32(Path(args.input_audio), TARGET_FS)
        raw_f32, dur = slice_and_gain_f32(raw_f32, TARGET_FS, args.start, args.duration, args.gain_db)

    with tempfile.TemporaryDirectory() as td:
        td_path = Path(td)
        in_f32 = td_path / "in.f32"
        fb_bin = td_path / "fb.bin"
        out_f32 = td_path / "out.f32"

        cmd = [
            str(sim_bin),
            "--out", str(fb_bin),
            "--mode", args.mode,
            "--freq", str(args.freq),
            "--bits", str(args.bits),
            "--theme", args.theme,
            "--input", args.input_badge,
        ]
        if args.mode != "alias":
            in_f32.write_bytes(raw_f32)
            cmd.extend(["--in", str(in_f32)])
        if args.frozen:
            cmd.append("--frozen")
        if args.out_wav is not None and args.mode != "alias":
            cmd.extend(["--out-f32", str(out_f32)])

        subprocess.run(cmd, check=True)
        rgb = argb8888_le_to_rgb(fb_bin.read_bytes())
        write_png_rgb(args.output_png, WIDTH, HEIGHT, rgb)
        if args.out_wav is not None and args.mode != "alias":
            save_f32_as_wav(out_f32, args.out_wav, TARGET_FS)

    if args.mode == "alias":
        print(f"Rendered {args.output_png} ({WIDTH}x{HEIGHT}, theme={args.theme}, mode=alias, fin={args.freq:.0f}Hz)")
    else:
        print(f"Rendered {args.output_png} ({WIDTH}x{HEIGHT}, theme={args.theme}, mode={args.mode}, "
              f"bits={args.bits}, audio={dur:.2f}s)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
