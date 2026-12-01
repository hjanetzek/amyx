#!/usr/bin/env python3
"""check_notes.py -- every note sounds: a render of notes FIRST..LAST (one per STEP seconds, as
test_bitexact.sh's notes script) must have output in each note's window, and, with numpy, the
fundamental within 50 cents of the note (an instrument plugin regression test: no notes dropped,
quantized or mistuned).
  check_notes.py WAV LABEL [FIRST LAST STEP]    exit 1 on a failure"""
import math
import struct
import sys

NAMES = "C C# D D# E F F# G G# A A# B".split()


def read_wav(path):
    """(rate, mono float samples) of a PCM16 or float32 WAV (RIFF chunks walked, no wave module)"""
    data = open(path, "rb").read()
    pos, fmt, raw = 12, None, None
    while pos + 8 <= len(data):
        cid, size = data[pos:pos + 4], struct.unpack("<I", data[pos + 4:pos + 8])[0]
        body = data[pos + 8:pos + 8 + size]
        if cid == b"fmt ":
            fmt = struct.unpack("<HHIIHH", body[:16])
        elif cid == b"data":
            raw = body
        pos += 8 + size + (size & 1)
    tag, ch, rate, _, _, bits = fmt
    if tag == 3 and bits == 32:
        x = struct.unpack(f"<{len(raw) // 4}f", raw[:len(raw) // 4 * 4])
    elif tag == 1 and bits == 16:
        x = [v / 32768.0 for v in struct.unpack(f"<{len(raw) // 2}h", raw[:len(raw) // 2 * 2])]
    else:
        raise SystemExit(f"{path}: unsupported WAV format {tag}/{bits}")
    return rate, [sum(x[i:i + ch]) / ch for i in range(0, len(x) - ch + 1, ch)]


def main():
    path, label = sys.argv[1], sys.argv[2]
    first, last, step = (int(sys.argv[3]), int(sys.argv[4]), float(sys.argv[5])) if len(sys.argv) > 5 else (36, 96, 0.5)
    rate, x = read_wav(path)
    try:
        import numpy as np
    except ImportError:
        np = None
    dead, off = [], []
    for i, n in enumerate(range(first, last + 1)):
        a = int(i * step * rate) + rate // 25   # 40 ms in: past the attack
        seg = x[a:a + 8192]
        name = f"{NAMES[n % 12]}{n // 12 - 1}"
        e = sum(v * v for v in seg) / max(1, len(seg))
        if e < 1e-7:   # -70 dBFS
            dead.append(name)
            continue
        if np is not None:
            w = np.asarray(seg) * np.hanning(len(seg))
            sp = np.abs(np.fft.rfft(w, 8 * len(w)))
            fr = np.fft.rfftfreq(8 * len(w), 1.0 / rate)
            exp = 440.0 * 2 ** ((n - 69) / 12)
            lo, hi = np.searchsorted(fr, exp / 1.6), np.searchsorted(fr, exp * 1.6)
            c = 1200 * math.log2(fr[lo + int(np.argmax(sp[lo:hi]))] / exp)
            if abs(c) > 50:
                off.append(f"{name}({c:+.0f}c)")
    ok = not dead and not off
    print(f"  {'ok   ' if ok else 'FAIL '} {label}: notes {first}..{last} sound"
          + ("" if np is not None else " (no numpy: energy only)")
          + (f"; silent: {' '.join(dead)}" if dead else "") + (f"; off pitch: {' '.join(off)}" if off else ""))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
