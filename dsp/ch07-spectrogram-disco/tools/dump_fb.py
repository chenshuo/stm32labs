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
import struct
import subprocess
import sys
import tempfile
import zlib
from pathlib import Path

WIDTH = 800
HEIGHT = 480
FB_ADDR = "0xC0000000"
FB_BYTES = WIDTH * HEIGHT * 4  # 1,536,000 bytes (ARGB8888)


def write_png_rgb(path: Path, width: int, height: int, rgb_bytes: bytes) -> None:
    stride = width * 3
    raw = bytearray((stride + 1) * height)
    for y in range(height):
        src_off = y * stride
        dst_off = y * (stride + 1)
        raw[dst_off] = 0
        raw[dst_off + 1 : dst_off + 1 + stride] = rgb_bytes[src_off : src_off + stride]

    def chunk(tag: bytes, data: bytes) -> bytes:
        crc = zlib.crc32(tag + data) & 0xFFFFFFFF
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", crc)

    ihdr = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    idat = zlib.compress(bytes(raw), level=6)
    png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", idat) + chunk(b"IEND", b"")
    path.write_bytes(png)


def argb8888_le_to_rgb(fb_bytes: bytes) -> bytes:
    if len(fb_bytes) != FB_BYTES:
        raise ValueError(f"Expected {FB_BYTES} bytes, got {len(fb_bytes)}")
    try:
        import numpy as np
        arr = np.frombuffer(fb_bytes, dtype=np.uint8).reshape(HEIGHT, WIDTH, 4)
        return arr[:, :, 2::-1].tobytes()
    except ImportError:
        rgb = bytearray(WIDTH * HEIGHT * 3)
        j = 0
        for i in range(0, FB_BYTES, 4):
            rgb[j] = fb_bytes[i + 2]
            rgb[j + 1] = fb_bytes[i + 1]
            rgb[j + 2] = fb_bytes[i]
            j += 3
        return bytes(rgb)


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
    args.output_png.parent.mkdir(parents=True, exist_ok=True)
    write_png_rgb(args.output_png, WIDTH, HEIGHT, rgb)
    print(f"Saved {args.output_png} ({WIDTH}x{HEIGHT})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
