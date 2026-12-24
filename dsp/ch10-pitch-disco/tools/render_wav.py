#!/usr/bin/env python3
"""
Render a pixel-exact 800x480 STM32F769I-DISCO Ch10 Pitch Shifter & Auto-Tune
screenshot (PNG) — and optionally export the real-time shifted/auto-tuned WAV —
from any .wav/.flac/.mp3 file or built-in Chapter 10.5.2 test melody.

Examples:
  # Chapter 10.5.2 out-of-tune 4-note melody (C4, D4+45c, E4-40c, C4) -> Auto-Tune
  python3 render_wav.py synth:autotune ch10_atune_light.png --theme light --mode autotune --out-wav atune.wav

  # Real audio shifted up +5 semitones with WSOLA
  python3 render_wav.py voice.wav ch10_shift.png --theme light --mode shift --semi 5 --out-wav voice_up5.wav

  # Compare WSOLA vs naive Fairbanks OLA on a 440 Hz tone
  python3 render_wav.py synth:470 ch10_ola.png --theme light --mode shift --semi 7 --ola --out-wav tone_ola.wav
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

TARGET_FS = 32000


def synthesize_f32(spec: str, fs: int) -> bytes:
    """Synthesize 'synth:autotune' (Ch10.5.2 detuned C4-D4-E4-C4) or 'synth:<hz>'."""
    body = spec[len("synth:") :]
    samples = []
    if body == "autotune":
        # Exact Ch10.5.2 detuned 4-note harmonic melody (0.85 s/note -> ~3.4 s across plot)
        notes_midi = [60.0, 62.45, 63.60, 60.0]
        note_dur = 0.85
        gap_dur = 0.06
        for m in notes_midi:
            f0 = 440.0 * (2.0 ** ((m - 69.0) / 12.0))
            n_note = int(round(note_dur * fs))
            fade = int(0.02 * fs)
            for i in range(n_note):
                t = i / fs
                env = 1.0
                if i < fade:
                    env = i / fade
                elif i > n_note - fade:
                    env = (n_note - i) / fade
                # Rich harmonic tone (like reed/string so YIN CMNDF shows harmonics)
                s = (
                    0.45 * math.sin(2.0 * math.pi * f0 * t)
                    + 0.25 * math.sin(2.0 * math.pi * 2.0 * f0 * t)
                    + 0.15 * math.sin(2.0 * math.pi * 3.0 * f0 * t)
                    + 0.08 * math.sin(2.0 * math.pi * 4.0 * f0 * t)
                )
                samples.append(0.65 * env * s)
            samples.extend([0.0] * int(round(gap_dur * fs)))
        # Remove trailing silence so YIN CMNDF panel displays the final voiced note
        samples = samples[: len(samples) - int(round(gap_dur * fs))]
    else:
        f0 = float(body)
        n = int(round(2.0 * fs))
        for i in range(n):
            t = i / fs
            s = (
                0.5 * math.sin(2.0 * math.pi * f0 * t)
                + 0.25 * math.sin(2.0 * math.pi * 2.0 * f0 * t)
                + 0.12 * math.sin(2.0 * math.pi * 3.0 * f0 * t)
            )
            samples.append(0.6 * s)
    return struct.pack(f"<{len(samples)}f", *samples)


def main() -> int:
    ap = argparse.ArgumentParser(description="Render STM32F769I-DISCO Ch10 Pitch & Auto-Tune PNG/WAV")
    ap.add_argument("input_audio", help="Input .wav/.flac/.mp3 path, or 'synth:autotune' / 'synth:440'")
    ap.add_argument("output_png", type=Path, help="Output 800x480 PNG screenshot path")
    ap.add_argument("--theme", choices=["light", "dark"], default="light",
                    help="UI theme: light (white print-ready) or dark (default: light)")
    ap.add_argument("--mode", choices=["bypass", "shift", "autotune", "harmony"], default="autotune",
                    help="Operating mode (default: autotune)")
    ap.add_argument("--semi", type=int, default=4, help="Manual pitch shift in semitones -12..+12 (default: 4)")
    ap.add_argument("--ola", action="store_true", help="Use naive Fairbanks OLA instead of WSOLA")
    ap.add_argument("--input", dest="input_badge", choices=["line", "mic"], default="line",
                    help="Input source badge (default: line)")
    ap.add_argument("--frozen", action="store_true", help="Show FROZEN badge")
    ap.add_argument("--start", type=float, default=0.0, help="Start offset in seconds (default: 0)")
    ap.add_argument("--duration", type=float, default=None, help="Duration in seconds (default: full clip)")
    ap.add_argument("--gain-db", type=float, default=0.0, help="Optional input gain in dB (default: 0)")
    ap.add_argument("--out-wav", type=Path, default=None, help="Optional path to save processed 32 kHz WAV")
    args = ap.parse_args()

    sim_bin = compile_host_sim(
        "ch10_sim_host",
        sources=[
            TOOLS_DIR / "sim_host.c",
            PROJ_DIR / "Core" / "Src" / "pitch_engine.c",
            PROJ_DIR / "Core" / "Src" / "pitch_ui.c",
            FONTS_DIR / "font12.c",
            FONTS_DIR / "font16.c",
            FONTS_DIR / "font20.c",
        ],
        include_dirs=[PROJ_DIR / "Core" / "Inc", COMMON_DIR, FONTS_DIR],
        headers=[
            PROJ_DIR / "Core" / "Inc" / "pitch_engine.h",
            PROJ_DIR / "Core" / "Inc" / "pitch_ui.h",
            COMMON_DIR / "fb_draw.h",
            FONTS_DIR / "fonts.h",
        ],
    )

    if args.input_audio.startswith("synth:"):
        raw_f32 = synthesize_f32(args.input_audio, TARGET_FS)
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
            "--mode", args.mode,
            "--semi", str(args.semi),
            "--input", args.input_badge,
            "--fs", str(TARGET_FS),
        ]
        if args.ola:
            cmd.append("--ola")
        if args.frozen:
            cmd.append("--frozen")
        if args.out_wav is not None:
            cmd.extend(["--out-f32", str(out_f32)])

        subprocess.run(cmd, check=True)
        rgb = argb8888_le_to_rgb(fb_bin.read_bytes())
        write_png_rgb(args.output_png, WIDTH, HEIGHT, rgb)
        if args.out_wav is not None:
            save_f32_as_wav(out_f32, args.out_wav, TARGET_FS)

    print(f"Rendered {args.output_png} ({WIDTH}x{HEIGHT}, theme={args.theme}, mode={args.mode}, "
          f"semi={args.semi:+d}, algo={'OLA' if args.ola else 'WSOLA'}, audio={dur:.2f}s)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
