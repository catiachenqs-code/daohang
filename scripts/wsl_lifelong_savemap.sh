#!/bin/bash
# W2 快速验证：加载序列化底图 → lifelong 续建 → slam_toolbox 自己的 save_map
exec > /tmp/lifelong_savemap.log 2>&1
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 ROS_LOCALHOST_ONLY=1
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
echo "=== 起 lifelong（加载底图） ==="
# 确保配置指向序列化文件
sed -i 's|# map_file_name|map_file_name|; s|# map_start_pose|map_start_pose|; s|# map_start_at_dock|map_start_at_dock|' \
    /home/<user>/ranger_ws/install/ranger_mini_v3_nav2/share/ranger_mini_v3_nav2/config/slam_toolbox_lifelong.yaml 2>/dev/null

setsid ros2 launch ranger_mini_v3_nav2 slam_lifelong.launch.py rviz:=false \
    > /tmp/lifelong.log 2>&1 &
sleep 10
timeout -k 2 8 ros2 topic list 2>/dev/null | grep -qx "/map" && echo "LIFELONG_UP"
grep -i "error\|fail" /tmp/lifelong.log | head -3

echo "=== 巡逻（让 lifelong 处理扫描） ==="
cp /mnt/d/导航/scripts/patrol.py ~/patrol.py
setsid python3 -u ~/patrol.py > /tmp/patrol.log 2>&1 &
for i in $(seq 1 200); do
    grep -q "PATROL_DONE" /tmp/patrol.log 2>/dev/null && break
    sleep 5
done
sleep 3
pkill -9 -f "python3 -u ~/patrol.py" 2>/dev/null
echo "巡逻完成"

echo "=== 用 slam_toolbox 自己的 save_map ==="
timeout -k 2 15 ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap \
    "{name: {data: /home/<user>/lab_lifelong_v2}}" 2>&1 | tail -3
ls -la /home/<user>/lab_lifelong_v2* 2>/dev/null

echo "=== 分析结果 ==="
python3 - <<'PYEOF'
import yaml, os
pgm = '/home/<user>/lab_lifelong_v2.pgm'
yaml_f = '/home/<user>/lab_lifelong_v2.yaml'
if not os.path.exists(pgm):
    print('MAP_FILE_MISSING')
    raise SystemExit(1)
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
print(f'门洞({5.7},{3.35}): {cc(5.7, 3.35)}')
print(f'隔断墙({5.7},{1.8}): {cc(5.7, 1.8)}')
print(f'空地({4.0},{3.0}): {cc(4.0, 3.0)}')
print(f'出生点({2.3},{2.4}): {cc(2.3, 2.4)}')
if occ > 200 and free > 3000:
    print('SAVEMAP_PASS（地图有实质内容）')
else:
    print(f'SAVEMAP_SPARSE（occ={occ}, free={free}）')
PYEOF
echo SAVEMAP_DONE
