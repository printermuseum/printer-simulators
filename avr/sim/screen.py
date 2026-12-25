#!/usr/bin/env python3
"""Pictures of the printer's 128x64 screen out of an events.jsonl, no packages needed.
usage: screen.py EVENTS.jsonl OUT.png [SECONDS ...]     the screen as it stood at these times (without times: six spread over the run)"""
import json, struct, sys, zlib

shots = [(e["t"], e["bitmap"], e.get("text")) for e in map(json.loads, open(sys.argv[1])) if e["kind"] == "screen" and "bitmap" in e]
if not shots:
    sys.exit("no 128x64 screen in this run (screens with letters are in the events as text)")
times = [float(x) for x in sys.argv[3:]] or [shots[(len(shots) - 1) * k // 5][0] for k in range(6)]
pick = [max((s for s in shots if s[0] <= t), default=shots[0], key=lambda s: s[0]) for t in times]
# text rows of the character layer are drawn with a small built-in pattern only where the firmware uses it (boot screens): printed instead
Z, GAP, COLS = 3, 8, 3
rows = (len(pick) + COLS - 1) // COLS
w, h = COLS * (128 * Z + GAP) + GAP, rows * (64 * Z + GAP) + GAP
img = [bytearray(b"\xff\xff\xff" * w) for _ in range(h)]
for i, (t, bits, text) in enumerate(pick):
    b = bytes.fromhex(bits)
    x0, y0 = GAP + i % COLS * (128 * Z + GAP), GAP + i // COLS * (64 * Z + GAP)
    for y in range(64 * Z):
        for x in range(128 * Z):
            on = b[(y // Z) * 16 + x // Z // 8] >> (7 - x // Z % 8) & 1
            img[y0 + y][(x0 + x) * 3:(x0 + x) * 3 + 3] = b"\x10\x30\x90" if on else b"\xc8\xe0\xf0"
    print(f"picture {i + 1}: {t:.1f} s" + (f"  text layer: {text}" if text else ""))
raw = b"".join(b"\0" + bytes(r) for r in img)
chunk = lambda k, d: struct.pack(">I", len(d)) + k + d + struct.pack(">I", zlib.crc32(k + d))
open(sys.argv[2], "wb").write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0)) + chunk(b"IDAT", zlib.compress(raw)) + chunk(b"IEND", b""))
