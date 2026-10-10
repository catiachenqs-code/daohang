#!/bin/bash
python3 - <<'EOF'
with open('/home/<user>/lab.pgm','rb') as f:
    magic=f.readline().strip()
    dims=f.readline()
    while dims.startswith(b'#'): dims=f.readline()
    w,h=(int(v) for v in dims.split()); f.readline()
    data=f.read()
origin_x = 1.26
# 东侧墙带: 地图x >= 10.9 的占用格统计
cells = []
for r in range(h):
    for c in range(w):
        if data[r*w+c] == 0:
            mx = origin_x + c*0.05
            if mx >= 10.9:
                cells.append((mx, r))
print("east band (x>=10.9) occupied cells:", len(cells))
if cells:
    rows = sorted(r for _, r in cells)
    cols = sorted(mx for mx, _ in cells)
    print("columns(x):", [f"{c:.2f}" for c in sorted(set(cols))])
    print("row span:", rows[0], "->", rows[-1], f"= {(rows[-1]-rows[0])*0.05:.1f}m vertical")
    print("map height:", h, "px =", f"{h*0.05:.1f}m")
# 对照: 西墙带 (x <= 1.45)
west = sum(1 for r in range(h) for c in range(w)
           if data[r*w+c]==0 and origin_x+c*0.05 <= 1.45)
print("west band (x<=1.45) occupied cells:", west)
EOF
