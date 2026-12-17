#!/usr/bin/env python3
"""
Render a pixel-exact 800x480 STM32F769I-DISCO Ch1 Bode Plotter screenshot (PNG)
by running the exact bode_engine.c 48 kHz lock-in sweep through a simulated DUT.

Examples:
  python3 render_bode.py ch01_rlc_light.png --dut rlc:1000:2.5 --theme light
  python3 render_bode.py ch01_rc_light.png  --dut rc:1000 --theme light
  python3 render_bode.py ch01_notch_dark.png --dut notch:2000:10 --theme dark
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
from disco_fb import HEIGHT, WIDTH, argb8888_le_to_rgb, compile_host_sim, write_png_rgb


def main() -> int:
    ap = argparse.ArgumentParser(description="Render STM32F769I-DISCO Ch1 Bode Plotter PNG")
    ap.add_argument("output_png", type=Path, help="Output 800x480 PNG path")
    ap.add_argument("--dut", default="rlc:1000:2.5",
                    help="Simulated DUT: rc:<fc> | rlc:<fc>:<Q> | notch:<fc>:<Q> | through")
    ap.add_argument("--theme", choices=["light", "dark"], default="light",
                    help="UI theme: light (white print-ready) or dark (default: light)")
    args = ap.parse_args()

    sim_bin = compile_host_sim(
        "ch01_bode_sim_host",
        sources=[
            TOOLS_DIR / "sim_host.c",
            PROJ_DIR / "Core" / "Src" / "bode_engine.c",
            PROJ_DIR / "Core" / "Src" / "bode_ui.c",
            FONTS_DIR / "font12.c",
            FONTS_DIR / "font16.c",
            FONTS_DIR / "font20.c",
        ],
        include_dirs=[PROJ_DIR / "Core" / "Inc", COMMON_DIR, FONTS_DIR],
        headers=[
            PROJ_DIR / "Core" / "Inc" / "bode_engine.h",
            PROJ_DIR / "Core" / "Inc" / "bode_ui.h",
            COMMON_DIR / "fb_draw.h",
            FONTS_DIR / "fonts.h",
        ],
    )

    with tempfile.TemporaryDirectory() as td:
        fb_bin = Path(td) / "fb.bin"
        subprocess.run([str(sim_bin), "--out", str(fb_bin), "--dut", args.dut, "--theme", args.theme], check=True)
        rgb = argb8888_le_to_rgb(fb_bin.read_bytes())
        write_png_rgb(args.output_png, WIDTH, HEIGHT, rgb)

    print(f"Rendered {args.output_png} ({WIDTH}x{HEIGHT}, dut={args.dut}, theme={args.theme})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
