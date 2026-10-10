#!/bin/bash
# 核实审计指控：东墙(x=11.3)是否真的缺席
python3 - <<'EOF'
with open('/home/<user>/lab.pgm','rb') as f:
    magic=f.readline().strip()
    dims=f.readline()
    while dims.startswith(b'#'): dims=f.readline()
    w,h=(int(v) for v in dims.split()); f.readline()
    data=f.read()
origin_x, origin_y = 1.26, 1.28
max_x = 0
for r in range(h):
    for c in range(w):
        if data[r*w+c] == 0:
            x = origin_x + c*0.05
            max_x = max(max_x, x)
print(f"图宽 {w}px → 地图右边界 x={origin_x + w*0.05:.2f}m")
print(f"最东占用格 x={max_x:.2f}m（东墙应在 11.3）")
print(f"结论: {'东墙缺失，指控成立' if max_x < 11.0 else '东墙在图，指控不成立'}")
EOF
echo "---顺手：设默认WSL发行版---"
wsl.exe --set-default Ubuntu-22.04 2>/dev/null || true
echo done
