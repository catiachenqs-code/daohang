#!/usr/bin/env python3
"""审计 lab.pgm 的南带覆盖：底行占据/未知统计 + 与北/西/东墙对比。"""
import sys

def read_pgm(path):
    with open(path, "rb") as f:
        data = f.read()
    # P5 头：magic, width, height, maxval（可含 # 注释行）
    tokens, i = [], 0
    while len(tokens) < 4:
        # 跳过空白
        while data[i:i+1].isspace():
            i += 1
        if data[i:i+1] == b"#":
            while data[i:i+1] not in (b"\n", b""):
                i += 1
            continue
        j = i
        while not data[j:j+1].isspace():
            j += 1
        tokens.append(data[i:j])
        i = j
    i += 1  # 最后一个空白
    w, h = int(tokens[1]), int(tokens[2])
    return w, h, data[i:i + w * h]

path = sys.argv[1] if len(sys.argv) > 1 else "lab.pgm"
w, h, px = read_pgm(path)
OCC, UNK, FRE = 0, 205, 254  # nav2 三值：占据/未知/自由（按占据格灰度接近 0）

def row_stats(y):
    row = px[y * w:(y + 1) * w]
    occ = sum(1 for v in row if v < 100)
    unk = sum(1 for v in row if 100 <= v < 240)
    fre = sum(1 for v in row if v >= 240)
    return occ, unk, fre

print(f"{path}: {w}x{h}")
print("南带（底 8 行）每行 [occ, unk, fre]：")
for y in range(h - 8, h):
    print(f"  row {y}: {row_stats(y)}")
print("对照——北带（顶 8 行）：")
for y in range(0, 8):
    print(f"  row {y}: {row_stats(y)}")

# 各墙占据总量（找连续墙线）
col_occ = [sum(1 for y in range(h) if px[y * w + x] < 100) for x in range(w)]
row_tot = [row_stats(y)[0] for y in range(h)]
print(f"最左 5 列占据和: {sum(col_occ[:5])}, 最右 5 列: {sum(col_occ[-5:])}")
print(f"顶 5 行占据和: {sum(row_tot[:5])}, 底 5 行: {sum(row_tot[-5:])}")
