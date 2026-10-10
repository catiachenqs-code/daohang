#!/bin/bash
python3 - <<'EOF'
with open('/home/<user>/lab.pgm','rb') as f:
    magic=f.readline().strip()          # P5
    dims=f.readline()
    while dims.startswith(b'#'): dims=f.readline()
    w,h=(int(v) for v in dims.split()); f.readline()
    data=f.read()
origin_x=1.26
east=[(origin_x+c*0.05, r) for r in range(h) for c in range(w)
      if data[r*w+c]==0 and origin_x+c*0.05>=10.9]
rows=sorted(r for _,r in east)
occ=sum(1 for v in data if v==0); free=sum(1 for v in data if v==254)
print(f'图幅: {w}x{h} @0.05 → 覆盖 {w*0.05:.1f}x{h*0.05:.1f} m')
print(f'占用 {100*occ/(w*h):.1f}%  空闲 {100*free/(w*h):.1f}%  未知 {100-100*(occ+free)/(w*h):.1f}%')
print(f'东侧带(x>=10.9)占用格: {len(east)} 个（v1=1，合格线：80+ 且纵向~4m）')
if east:
    print(f'纵向跨度: {(rows[-1]-rows[0])*0.05:.1f}m')
    print(f'最东占用 x={max(x for x,_ in east):.2f}m（东墙面应在11.2~11.3）')
EOF
