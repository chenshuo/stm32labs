#!/usr/bin/env python3
"""
Capture a pixel-exact 800x480 PNG screenshot directly from a connected
STM32F769I-DISCO board's LTDC SDRAM framebuffer (0xC0000000, ARGB8888)
over ST-LINK SWD — works with ALL DISCO LCD labs (Ch4 EQ, Ch6 FFT, Ch7 Spectrogram).

Requires STM32_Programmer_CLI in PATH (or pass --from-bin for an existing raw dump
created with GDB `dump binary memory fb.bin 0xC0000000 0xC0177000` or OpenOCD).

Examples:
  python3 dump_fb.py screenshot.png
  python3 dump_fb.py screenshot.png --from-bin fb.bin
"""

import argparse
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from disco_fb import FB_ADDR, FB_BYTES, HEIGHT, WIDTH, argb8888_le_to_rgb, write_png_rgb


def main() -> int:
    ap = argparse.ArgumentParser(description="Capture 800x480 LCD framebuffer from STM32F769I-DISCO")
    ap.add_argument("output_png", type=Path, help="Output PNG screenshot path")
    ap.add_argument("--from-bin", type=Path, default=None,
                    help="Convert an existing 1,536,000-byte raw ARGB8888 dump instead of reading SWD")
    ap.add_argument("--addr", default=FB_ADDR, help=f"SDRAM framebuffer address (default: {FB_ADDR})")
    ap.add_argument("--cli", default="STM32_Programmer_CLI",
                    help="Path to STM32_Programmer_CLI binary")
    args = ap.parse_args()

    if args.from_bin is not None:
        raw = args.from_bin.read_bytes()
    else:
        cli = shutil.which(args.cli) or args.cli
        with tempfile.TemporaryDirectory() as td:
            dump_path = Path(td) / "fb.bin"
            cmd = [cli, "-c", "port=SWD", "mode=HotPlug", "-u", args.addr, str(FB_BYTES), str(dump_path)]
            print("Running:", " ".join(cmd))
            subprocess.run(cmd, check=True)
            raw = dump_path.read_bytes()

    rgb = argb8888_le_to_rgb(raw)
    write_png_rgb(args.output_png, WIDTH, HEIGHT, rgb)
    print(f"Saved {args.output_png} ({WIDTH}x{HEIGHT})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
