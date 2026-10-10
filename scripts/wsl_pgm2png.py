#!/usr/bin/env python3
"""PGM → PNG（无依赖，纯 zlib），把 SLAM 地图转成可查看的 PNG。"""
import struct
import sys
import zlib

src, dst = sys.argv[1], sys.argv[2]
with open(src, "rb") as f:
    magic = f.readline().strip()
    assert magic == b"P5", magic
    dims = f.readline()
    while dims.startswith(b"#"):
        dims = f.readline()
    w, h = (int(v) for v in dims.split())
    f.readline()
    data = f.read()

def chunk(tag, payload):
    c = struct.pack(">I", len(payload)) + tag + payload
    return c + struct.pack(">I", zlib.crc32(tag + payload) & 0xFFFFFFFF)

raw = b"".join(
    b"\x00" + bytes(data[y * w:(y + 1) * w]) for y in range(h - 1, -1, -1))
png = (b"\x89PNG\r\n\x1a\n"
       + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 0, 0, 0, 0))
       + chunk(b"IDAT", zlib.compress(raw, 9))
       + chunk(b"IEND", b""))
with open(dst, "wb") as f:
    f.write(png)
print(f"OK {w}x{h} -> {dst}")
