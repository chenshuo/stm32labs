#!/usr/bin/env python3
"""
Render a pixel-exact 800x480 STM32F769I-DISCO Ch4 7-Band IIR EQ screenshot (PNG)
using the exact biquad_eq.c RBJ coefficients and eq_ui.c framebuffer renderer.

Examples:
  python3 render_eq.py ch04_eq_vshape_light.png --preset vshape --theme light
  python3 render_eq.py ch04_eq_vocal_light.png  --preset vocal  --theme light
  python3 render_eq.py ch04_eq_custom.png --gains "8,4,-3,-5,2,6,4" --theme light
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
    ap = argparse.ArgumentParser(description="Render STM32F769I-DISCO Ch4 7-Band IIR EQ PNG")
    ap.add_argument("output_png", type=Path, help="Output 800x480 PNG path")
    ap.add_argument("--preset", choices=["flat", "bass", "vocal", "vshape", "phone"], default="vshape",
                    help="EQ preset (default: vshape)")
    ap.add_argument("--gains", default=None, help="Optional 7 comma-separated dB gains (e.g. '6,3,-2,0,4,6,3')")
    ap.add_argument("--theme", choices=["light", "dark"], default="light",
                    help="UI theme: light (white print-ready) or dark (default: light)")
    ap.add_argument("--bypass", action="store_true", help="Show BYPASS state")
    ap.add_argument("--band", type=int, default=3, help="Highlighted slider band 0..6 (default: 3)")
    args = ap.parse_args()

    sim_bin = compile_host_sim(
        "ch04_eq_sim_host",
        sources=[
            TOOLS_DIR / "sim_host.c",
            PROJ_DIR / "Core" / "Src" / "biquad_eq.c",
            PROJ_DIR / "Core" / "Src" / "eq_ui.c",
            FONTS_DIR / "font12.c",
            FONTS_DIR / "font16.c",
            FONTS_DIR / "font20.c",
        ],
        include_dirs=[PROJ_DIR / "Core" / "Inc", COMMON_DIR, FONTS_DIR],
        headers=[
            PROJ_DIR / "Core" / "Inc" / "biquad_eq.h",
            PROJ_DIR / "Core" / "Inc" / "eq_ui.h",
            COMMON_DIR / "fb_draw.h",
            FONTS_DIR / "fonts.h",
        ],
    )

    with tempfile.TemporaryDirectory() as td:
        fb_bin = Path(td) / "fb.bin"
        cmd = [str(sim_bin), "--out", str(fb_bin), "--preset", args.preset,
               "--theme", args.theme, "--band", str(args.band)]
        if args.gains:
            cmd.extend(["--gains", args.gains])
        if args.bypass:
            cmd.append("--bypass")
        subprocess.run(cmd, check=True)
        rgb = argb8888_le_to_rgb(fb_bin.read_bytes())
        write_png_rgb(args.output_png, WIDTH, HEIGHT, rgb)

    print(f"Rendered {args.output_png} ({WIDTH}x{HEIGHT}, preset={args.preset}, theme={args.theme})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
