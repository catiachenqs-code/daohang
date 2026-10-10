#!/bin/bash
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash
echo "=== 清掉卡住的巡逻器 ==="
pkill -f patrol.py 2>/dev/null; sleep 2
echo "=== 保存地图 ==="
ros2 run nav2_map_server map_saver_cli -f /home/<user>/lab 2>&1 | tail -2
cp /home/<user>/lab.pgm /home/<user>/lab.yaml ~/ranger_ws/src/ranger_mini_v3_nav2/maps/
ls -la ~/ranger_ws/src/ranger_mini_v3_nav2/maps/ | grep lab
echo ""
echo "=== 地图体检 ==="
python3 - <<'EOF'
with open('/home/<user>/lab.pgm','rb') as f:
    magic=f.readline().strip()
    dims=f.readline()
    while dims.startswith(b'#'): dims=f.readline()
    w,h=(int(v) for v in dims.split()); f.readline()
    data=f.read()
occ=sum(1 for v in data if v==0); free=sum(1 for v in data if v==254)
print(f'尺寸: {w}x{h} @0.05m → 覆盖 {w*0.05:.1f}x{h*0.05:.1f} m')
print(f'占用 {100*occ/(w*h):.1f}%  空闲 {100*free/(w*h):.1f}%  未知 {100-100*(occ+free)/(w*h):.1f}%')
EOF
cat ~/ranger_ws/src/ranger_mini_v3_nav2/maps/lab.yaml
echo "=== MAP_FINISH_DONE ==="
