#!/usr/bin/env python3
"""核查 lab.pgm 是否包含 wall_partition_south（x 5.60~5.80, y 1.30~2.30）这堵隔断墙。"""
import os
import numpy as np
import yaml

D = "/mnt/d/导航"
meta = yaml.safe_load(open(f"{D}/ranger_mini_v3_nav2/maps/lab.yaml", encoding="utf-8"))
img = os.path.join(os.path.dirname(f"{D}/ranger_mini_v3_nav2/maps/lab.yaml"), meta["image"])
raw = open(img, "rb").read()
idx = 2
toks = []
while len(toks) < 3:
    while raw[idx:idx + 1].isspace():
        idx += 1
    if raw[idx:idx + 1] == b"#":
        while raw[idx:idx + 1] != b"\n":
            idx += 1
        continue
    s = idx
    while not raw[idx:idx + 1].isspace():
        idx += 1
    toks.append(int(raw[s:idx]))
idx += 1
w, h, _ = toks
grid = np.frombuffer(raw[idx:idx + w * h], dtype=np.uint8).reshape(h, w)
ox, oy, res = meta["origin"][0], meta["origin"][1], meta["resolution"]


def cell(x, y):
    return int((x - ox) / res), int((y - oy) / res)


print("map %dx%d res=%.3f origin=(%.3f,%.3f)" % (w, h, res, ox, oy))
print("PGM 像素值分布（0=占据，254=空闲）:", np.unique(grid)[:10], "...")
# 沿隔断墙中心线 x=5.70 扫描 y
print("\n沿 x=5.70（隔断墙中心）扫描 y，输出该格像素值：")
for y in np.arange(0.9, 5.6, 0.10):
    cx, cy = cell(5.70, y)
    v = grid[cy, cx] if 0 <= cy < h and 0 <= cx < w else -1
    print("  y=%.2f cell=(%d,%d) px=%s" % (y, cx, cy, v))
print("\n隔断墙盒内（x 5.60~5.80, y 1.30~2.30）占据格统计：")
occ = 0
tot = 0
for x in np.arange(5.60, 5.81, 0.05):
    for y in np.arange(1.30, 2.31, 0.05):
        cx, cy = cell(x, y)
        if 0 <= cy < h and 0 <= cx < w:
            tot += 1
            if grid[cy, cx] < 50:
                occ += 1
print("  占据 %d / %d" % (occ, tot))
