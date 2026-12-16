"""
Shared helpers for STM32F769I-DISCO 800x480 ARGB8888 framebuffer screenshots
and native host-simulator compilation/execution across DSP labs (Ch6, Ch7, ...).

Zero third-party Python dependencies required for PNG writing or PCM16 WAV I/O
(uses ffmpeg or soundfile automatically when decoding FLAC/MP3 or resampling).
"""

import os
import shutil
import struct
import subprocess
import tempfile
import wave
import zlib
from pathlib import Path
from typing import Iterable

WIDTH = 800
HEIGHT = 480
FB_ADDR = "0xC0000000"
FB_BYTES = WIDTH * HEIGHT * 4  # 1,536,000 bytes (ARGB8888)


def write_png_rgb(path: Path, width: int, height: int, rgb_bytes: bytes) -> None:
    """Write an 8-bit RGB PNG using only Python stdlib (no Pillow required)."""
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
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(png)


def argb8888_le_to_rgb(fb_bytes: bytes) -> bytes:
    """Convert STM32/host little-endian ARGB8888 (B, G, R, A) buffer to packed RGB."""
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
            rgb[j] = fb_bytes[i + 2]      # R
            rgb[j + 1] = fb_bytes[i + 1]  # G
            rgb[j + 2] = fb_bytes[i]      # B
            j += 3
        return bytes(rgb)


def compile_host_sim(
    bin_name: str,
    sources: Iterable[Path],
    include_dirs: Iterable[Path],
    headers: Iterable[Path] = (),
) -> Path:
    """Incrementally compile a -DHOST_SIM binary into the system temp directory."""
    src_list = [Path(s) for s in sources]
    inc_list = [Path(d) for d in include_dirs]
    hdr_list = [Path(h) for h in headers]
    bin_path = Path(tempfile.gettempdir()) / bin_name

    newest_src = max(p.stat().st_mtime for p in src_list + hdr_list)
    if not bin_path.exists() or bin_path.stat().st_mtime < newest_src:
        cc = os.environ.get("CC", "gcc")
        cmd = [
            cc, "-O2", "-Wall", "-DHOST_SIM",
            *[f"-I{d}" for d in inc_list],
            *[str(s) for s in src_list],
            "-lm", "-o", str(bin_path),
        ]
        subprocess.run(cmd, check=True)
    return bin_path


def load_audio_mono_f32(audio_path: Path, target_fs: int) -> bytes:
    """Decode any audio file to mono float32 little-endian bytes at target_fs."""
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


def slice_and_gain_f32(raw_f32: bytes, fs: int, start_sec: float = 0.0,
                       duration_sec: float | None = None, gain_db: float = 0.0) -> tuple[bytes, float]:
    """Slice a raw float32 stream and optionally apply linear gain in dB."""
    n_total = len(raw_f32) // 4
    i0 = max(0, int(round(start_sec * fs)))
    i1 = n_total if duration_sec is None else min(n_total, i0 + int(round(duration_sec * fs)))
    sliced = raw_f32[i0 * 4 : i1 * 4]
    if gain_db != 0.0:
        gain = 10.0 ** (gain_db / 20.0)
        count = len(sliced) // 4
        samples = struct.unpack(f"<{count}f", sliced)
        sliced = struct.pack(f"<{count}f", *(max(-1.0, min(1.0, s * gain)) for s in samples))
    return sliced, (i1 - i0) / float(fs)


def save_f32_as_wav(f32_path: Path, wav_path: Path, fs: int) -> None:
    raw = f32_path.read_bytes()
    count = len(raw) // 4
    floats = struct.unpack(f"<{count}f", raw[: count * 4])
    pcm = bytearray(count * 2)
    for i, x in enumerate(floats):
        v = max(-1.0, min(1.0, x))
        struct.pack_into("<h", pcm, i * 2, int(round(v * 32767.0)))
    wav_path.parent.mkdir(parents=True, exist_ok=True)
    with wave.open(str(wav_path), "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(fs)
        wf.writeframes(bytes(pcm))
