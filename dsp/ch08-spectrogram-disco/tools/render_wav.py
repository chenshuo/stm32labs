#!/usr/bin/env python3
"""
Render a pixel-exact 800x480 STM32F769I-DISCO Ch8 Spectrogram screenshot (PNG)
from any .wav / .flac / .mp3 audio file on Linux/macOS — no camera required!

Compiles and runs the exact same C DSP (spec_engine.c), framebuffer UI (spec_ui.c),
and ST sFONT bitmaps used on the STM32 board, supporting both:
  --theme light   White-background, high-contrast print-ready palette (for textbooks)
  --theme dark    Dark-slate + Inferno palette (default LCD look)

Examples:
  python3 render_wav.py poem.wav ch08_light.png --theme light --fft 1024
  python3 render_wav.py poem.flac ch08_log.png --theme light --scale log --fft 1024
  python3 render_wav.py noisy.wav ch08_dn.png --theme light --noise-sec 0.5 --denoise --out-wav clean.wav
"""

import argparse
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


def main() -> int:
    ap = argparse.ArgumentParser(description="Render STM32F769I-DISCO Ch8 Spectrogram PNG from audio")
    ap.add_argument("input_audio", type=Path, help="Input .wav / .flac / .mp3 file")
    ap.add_argument("output_png", type=Path, help="Output 800x480 PNG screenshot path")
    ap.add_argument("--theme", choices=["light", "dark"], default="light",
                    help="UI theme: light (white print-ready) or dark (default: light)")
    ap.add_argument("--fft", type=int, choices=[256, 512, 1024, 2048], default=1024,
                    help="STFT window size N (default: 1024)")
    ap.add_argument("--scale", choices=["lin", "log"], default="lin",
                    help="Frequency axis scale (default: lin)")
    ap.add_argument("--input", dest="input_badge", choices=["line", "mic"], default="line",
                    help="Input source badge shown on top bar (default: line)")
    ap.add_argument("--denoise", action="store_true", help="Enable 8B spectral subtraction denoiser")
    ap.add_argument("--noise-sec", type=float, default=None,
                    help="Learn noise profile over the first <sec> seconds before denoising")
    ap.add_argument("--frozen", action="store_true", help="Show FROZEN badge instead of LIVE")
    ap.add_argument("--start", type=float, default=0.0, help="Start offset in seconds (default: 0)")
    ap.add_argument("--duration", type=float, default=None, help="Duration in seconds (default: full clip)")
    ap.add_argument("--gain-db", type=float, default=0.0, help="Optional input gain in dB (default: 0)")
    ap.add_argument("--out-wav", type=Path, default=None, help="Optional path to save processed/denoised WAV")
    args = ap.parse_args()

    sim_bin = compile_host_sim(
        "ch08_sim_host",
        sources=[
            TOOLS_DIR / "sim_host.c",
            PROJ_DIR / "Core" / "Src" / "spec_engine.c",
            PROJ_DIR / "Core" / "Src" / "spec_ui.c",
            FONTS_DIR / "font12.c",
            FONTS_DIR / "font16.c",
            FONTS_DIR / "font20.c",
        ],
        include_dirs=[PROJ_DIR / "Core" / "Inc", COMMON_DIR, FONTS_DIR],
        headers=[
            PROJ_DIR / "Core" / "Inc" / "spec_engine.h",
            PROJ_DIR / "Core" / "Inc" / "spec_ui.h",
            COMMON_DIR / "fb_draw.h",
            COMMON_DIR / "host_rfft.h",
            FONTS_DIR / "fonts.h",
        ],
    )

    raw_f32 = load_audio_mono_f32(args.input_audio, TARGET_FS)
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
            "--fft", str(args.fft),
            "--scale", args.scale,
            "--input", args.input_badge,
            "--fs", str(TARGET_FS),
        ]
        if args.denoise:
            cmd.append("--denoise")
        if args.noise_sec is not None:
            cmd.extend(["--noise-sec", str(args.noise_sec)])
        if args.frozen:
            cmd.append("--frozen")
        if args.out_wav is not None:
            cmd.extend(["--out-f32", str(out_f32)])

        subprocess.run(cmd, check=True)

        rgb = argb8888_le_to_rgb(fb_bin.read_bytes())
        write_png_rgb(args.output_png, WIDTH, HEIGHT, rgb)
        if args.out_wav is not None:
            save_f32_as_wav(out_f32, args.out_wav, TARGET_FS)

    print(f"Rendered {args.output_png} ({WIDTH}x{HEIGHT}, theme={args.theme}, N={args.fft}, "
          f"scale={args.scale}, audio={dur:.2f}s)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
