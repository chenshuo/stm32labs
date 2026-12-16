#!/usr/bin/env python3
"""
Render a pixel-exact 800x480 STM32F769I-DISCO Ch7 Spectrogram screenshot (PNG)
from any .wav / .flac / .mp3 audio file on Linux/macOS — no camera required!

Compiles and runs the exact same C DSP (spec_engine.c), framebuffer UI (spec_ui.c),
and ST sFONT bitmaps used on the STM32 board, supporting both:
  --theme light   White-background, high-contrast print-ready palette (for textbooks)
  --theme dark    Dark-slate + Inferno palette (default LCD look)

Examples:
  python3 render_wav.py poem.wav ch07_light.png --theme light --fft 512
  python3 render_wav.py poem.flac ch07_log.png --theme light --scale log --fft 1024
  python3 render_wav.py noisy.wav ch07_dn.png --theme light --noise-sec 0.5 --denoise --out-wav clean.wav
"""

import argparse
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import wave
import zlib
from pathlib import Path

WIDTH = 800
HEIGHT = 480
TARGET_FS = 22050


def write_png_rgb(path: Path, width: int, height: int, rgb_bytes: bytes) -> None:
    """Write an 8-bit RGB PNG using only Python stdlib (no Pillow required)."""
    stride = width * 3
    # Prepend filter type 0 (None) to each scanline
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
    """Convert STM32/host little-endian ARGB8888 (B, G, R, A) buffer to packed RGB."""
    expected = WIDTH * HEIGHT * 4
    if len(fb_bytes) != expected:
        raise ValueError(f"Expected {expected} bytes, got {len(fb_bytes)}")
    try:
        import numpy as np
        arr = np.frombuffer(fb_bytes, dtype=np.uint8).reshape(HEIGHT, WIDTH, 4)
        # Little-endian uint32 0xAARRGGBB is stored in memory as [B, G, R, A]
        return arr[:, :, 2::-1].tobytes()
    except ImportError:
        rgb = bytearray(WIDTH * HEIGHT * 3)
        j = 0
        for i in range(0, expected, 4):
            rgb[j] = fb_bytes[i + 2]      # R
            rgb[j + 1] = fb_bytes[i + 1]  # G
            rgb[j + 2] = fb_bytes[i]      # B
            j += 3
        return bytes(rgb)


def ensure_sim_binary(tools_dir: Path) -> Path:
    proj_dir = tools_dir.parent
    repo_root = proj_dir.parent.parent
    fonts_dir = repo_root / "bsp" / "Fonts"

    sources = [
        tools_dir / "sim_host.c",
        proj_dir / "Core" / "Src" / "spec_engine.c",
        proj_dir / "Core" / "Src" / "spec_ui.c",
        fonts_dir / "font12.c",
        fonts_dir / "font16.c",
        fonts_dir / "font20.c",
    ]
    headers = [
        proj_dir / "Core" / "Inc" / "spec_engine.h",
        proj_dir / "Core" / "Inc" / "spec_ui.h",
        fonts_dir / "fonts.h",
    ]
    bin_path = Path(tempfile.gettempdir()) / "ch07_sim_host"

    newest_src = max(p.stat().st_mtime for p in sources + headers)
    if not bin_path.exists() or bin_path.stat().st_mtime < newest_src:
        cc = os.environ.get("CC", "gcc")
        cmd = [
            cc, "-O2", "-Wall", "-DHOST_SIM",
            f"-I{proj_dir / 'Core' / 'Inc'}",
            f"-I{fonts_dir}",
            *[str(s) for s in sources],
            "-lm", "-o", str(bin_path),
        ]
        subprocess.run(cmd, check=True)
    return bin_path


def load_audio_mono_f32(audio_path: Path, target_fs: int) -> bytes:
    """Decode any audio file to mono float32 little-endian bytes at target_fs."""
    # Prefer ffmpeg if available (handles flac/mp3/wav and high-quality resampling)
    if shutil.which("ffmpeg"):
        proc = subprocess.run(
            [
                "ffmpeg", "-v", "error",
                "-i", str(audio_path),
                "-ac", "1",
                "-ar", str(target_fs),
                "-f", "f32le",
                "-",
            ],
            capture_output=True,
            check=True,
        )
        return proc.stdout

    # Fallback 1: soundfile + scipy/numpy
    try:
        import numpy as np
        import soundfile as sf
        data, fs = sf.read(str(audio_path), dtype="float32", always_2d=True)
        mono = data.mean(axis=1)
        if fs != target_fs:
            try:
                from math import gcd
                from scipy.signal import resample_poly
                g = gcd(int(fs), int(target_fs))
                mono = resample_poly(mono, int(target_fs) // g, int(fs) // g).astype(np.float32)
            except ImportError:
                n_out = int(round(len(mono) * target_fs / fs))
                x_old = np.linspace(0.0, 1.0, len(mono), endpoint=False)
                x_new = np.linspace(0.0, 1.0, n_out, endpoint=False)
                mono = np.interp(x_new, x_old, mono).astype(np.float32)
        return mono.astype("<f4").tobytes()
    except ImportError:
        pass

    # Fallback 2: Python stdlib wave (PCM16 .wav)
    with wave.open(str(audio_path), "rb") as wf:
        ch = wf.getnchannels()
        sw = wf.getsampwidth()
        fs = wf.getframerate()
        raw = wf.readframes(wf.getnframes())
    if sw != 2:
        raise RuntimeError(f"Unsupported WAV sample width {sw} without ffmpeg/soundfile")
    import array
    samples = array.array("h")
    samples.frombytes(raw)
    if ch > 1:
        mono = [sum(samples[i : i + ch]) / (ch * 32768.0) for i in range(0, len(samples), ch)]
    else:
        mono = [s / 32768.0 for s in samples]
    if fs != target_fs:
        n_out = int(round(len(mono) * target_fs / fs))
        resampled = []
        ratio = (len(mono) - 1) / max(n_out - 1, 1)
        for i in range(n_out):
            pos = i * ratio
            idx = int(pos)
            frac = pos - idx
            s0 = mono[idx]
            s1 = mono[min(idx + 1, len(mono) - 1)]
            resampled.append(s0 + frac * (s1 - s0))
        mono = resampled
    return struct.pack(f"<{len(mono)}f", *mono)


def save_f32_as_wav(f32_path: Path, wav_path: Path, fs: int) -> None:
    raw = f32_path.read_bytes()
    count = len(raw) // 4
    floats = struct.unpack(f"<{count}f", raw[: count * 4])
    pcm = bytearray(count * 2)
    for i, x in enumerate(floats):
        v = max(-1.0, min(1.0, x))
        struct.pack_into("<h", pcm, i * 2, int(round(v * 32767.0)))
    with wave.open(str(wav_path), "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(fs)
        wf.writeframes(bytes(pcm))


def main() -> int:
    ap = argparse.ArgumentParser(description="Render STM32F769I-DISCO Ch7 Spectrogram PNG from audio")
    ap.add_argument("input_audio", type=Path, help="Input .wav / .flac / .mp3 file")
    ap.add_argument("output_png", type=Path, help="Output 800x480 PNG screenshot path")
    ap.add_argument("--theme", choices=["light", "dark"], default="light",
                    help="UI theme: light (white print-ready) or dark (default: light)")
    ap.add_argument("--fft", type=int, choices=[256, 512, 1024, 2048], default=512,
                    help="STFT window size N (default: 512)")
    ap.add_argument("--scale", choices=["lin", "log"], default="lin",
                    help="Frequency axis scale (default: lin)")
    ap.add_argument("--input", dest="input_badge", choices=["line", "mic"], default="line",
                    help="Input source badge shown on top bar (default: line)")
    ap.add_argument("--denoise", action="store_true", help="Enable 7B spectral subtraction denoiser")
    ap.add_argument("--noise-sec", type=float, default=None,
                    help="Learn noise profile over the first <sec> seconds before denoising")
    ap.add_argument("--frozen", action="store_true", help="Show FROZEN badge instead of LIVE")
    ap.add_argument("--start", type=float, default=0.0, help="Start offset in seconds (default: 0)")
    ap.add_argument("--duration", type=float, default=None, help="Duration in seconds (default: full clip)")
    ap.add_argument("--gain-db", type=float, default=0.0, help="Optional input gain in dB (default: 0)")
    ap.add_argument("--out-wav", type=Path, default=None, help="Optional path to save processed/denoised WAV")
    args = ap.parse_args()

    tools_dir = Path(__file__).resolve().parent
    sim_bin = ensure_sim_binary(tools_dir)

    raw_f32 = load_audio_mono_f32(args.input_audio, TARGET_FS)
    n_total = len(raw_f32) // 4
    i0 = max(0, int(round(args.start * TARGET_FS)))
    i1 = n_total if args.duration is None else min(n_total, i0 + int(round(args.duration * TARGET_FS)))
    raw_f32 = raw_f32[i0 * 4 : i1 * 4]

    if args.gain_db != 0.0:
        gain = 10.0 ** (args.gain_db / 20.0)
        count = len(raw_f32) // 4
        samples = struct.unpack(f"<{count}f", raw_f32)
        raw_f32 = struct.pack(f"<{count}f", *(max(-1.0, min(1.0, s * gain)) for s in samples))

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
        args.output_png.parent.mkdir(parents=True, exist_ok=True)
        write_png_rgb(args.output_png, WIDTH, HEIGHT, rgb)

        if args.out_wav is not None:
            args.out_wav.parent.mkdir(parents=True, exist_ok=True)
            save_f32_as_wav(out_f32, args.out_wav, TARGET_FS)

    dur = (i1 - i0) / TARGET_FS
    print(f"Rendered {args.output_png} ({WIDTH}x{HEIGHT}, theme={args.theme}, N={args.fft}, "
          f"scale={args.scale}, audio={dur:.2f}s)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
