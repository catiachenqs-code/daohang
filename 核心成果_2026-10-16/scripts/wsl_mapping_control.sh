#!/bin/bash
# 快速对照：纯 mapping 模式建图（和昨天同流程），验证环境是否劣化。
# 结果对比昨天 lab_v3.1（202×93，占据率高）→ 如果今天也差 = 环境问题。
exec > /tmp/mapping_control.log 2>&1
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-}

echo "=== 清场 ==="
pkill -f "laboratory_sim.launch"; pkill -f "[i]gn gazebo"
pkill -f async_slam_toolbox; sleep 3

echo "=== 起仿真 ==="
setsid ros2 launch ranger_mini_v3_gazebo laboratory_sim.launch.py \
    start_gazebo_gui:=false start_sensor_rviz:=false enable_cameras:=false \
    > /tmp/sim.log 2>&1 &
for i in $(seq 1 30); do
    sleep 5
    timeout -k 2 8 ros2 topic echo /scan_raw --once >/dev/null 2>&1 && break
done
echo "仿真就绪"

ros2 run ranger_mini_v3_gazebo cmd_vel_to_joints.py > /tmp/cmdvel.log 2>&1 &
echo "=== 起 mapping 建图 ==="
setsid ros2 launch ranger_mini_v3_nav2 slam.launch.py rviz:=false \
    > /tmp/slam_mapping.log 2>&1 &
sleep 10
timeout -k 2 8 ros2 topic list 2>/dev/null | grep -qx "/map" && echo "MAPPING_UP"

echo "=== 巡逻 ==="
cp /mnt/d/导航/scripts/patrol.py ~/patrol.py
setsid python3 -u ~/patrol.py > /tmp/patrol.log 2>&1 &
for i in $(seq 1 200); do
    grep -q "PATROL_DONE" /tmp/patrol.log 2>/dev/null && break
    sleep 5
done
sleep 5
pkill -9 -f "python3 -u ~/patrol.py" 2>/dev/null
echo "巡逻完成"

echo "=== 保存地图 ==="
ros2 run nav2_map_server map_saver_cli -f /home/<user>/lab_mapping_test 2>&1 | tail -1

echo "=== 分析 ==="
python3 - <<'PYEOF'
import yaml, os
pgm = '/home/<user>/lab_mapping_test.pgm'
yaml_f = '/home/<user>/lab_mapping_test.yaml'
if not os.path.exists(pgm):
    print('MAP_MISSING'); raise SystemExit(1)
m = yaml.safe_load(open(yaml_f))
with open(pgm, 'rb') as f:
    magic = f.readline()
    line = f.readline()
    while line.startswith(b'#'):
        line = f.readline()
    w, h = (int(v) for v in line.split())
    f.readline()
    data = f.read()
from collections import Counter
cnt = Counter(data)
occ = sum(v for k, v in cnt.items() if k < 100)
free = cnt.get(254, 0)
unk = cnt.get(205, 0)
total = w * h
print(f'图幅: {w}x{h}={total}  占据: {occ}({occ/total*100:.1f}%)  自由: {free}({free/total*100:.1f}%)  未知: {unk}({unk/total*100:.1f}%)')
ox, oy = m['origin'][0], m['origin'][1]
res = m['resolution']
def cc(x, y):
    cx, cy = int((x - ox) / res), int((y - oy) / res)
    if 0 <= cx < w and 0 <= cy < h:
        return data[cy * w + cx]
    return None
print(f'门洞: {cc(5.7, 3.35)}  隔断墙: {cc(5.7, 1.8)}  空地: {cc(4.0, 3.0)}  出生点: {cc(2.3, 2.4)}')
if occ > 200 and free > 3000:
    print('MAPPING_CONTROL_PASS（环境和昨天一样好）')
else:
    print(f'MAPPING_CONTROL_FAIL（环境劣化：occ={occ}, free={free}）')
PYEOF
echo CONTROL_DONE
