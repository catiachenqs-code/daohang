#!/bin/bash
# SLAM 自动建图 v2：清场 → 同步launch修复 → 转换器 → slam → 巡逻 → 存图
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash

echo "=== -1) 清掉测试残留料堆 ==="
ign service -s /world/laboratory/remove --reqtype ignition.msgs.Entity \
  --reptype ignition.msgs.Boolean --timeout 3000 \
  --req 'name: "pile_extra_1" type: MODEL' 2>&1 | head -1
ign service -s /world/laboratory/remove --reqtype ignition.msgs.Entity \
  --reptype ignition.msgs.Boolean --timeout 3000 \
  --req 'name: "pile_extra_1_0" type: MODEL' 2>&1 | head -1

echo "=== 0) 同步修复的 launch 与巡逻器到 Linux 文件系统 ==="
cp /mnt/d/导航/ranger_mini_v3_nav2/launch/slam.launch.py ~/ranger_ws/src/ranger_mini_v3_nav2/launch/
cp /mnt/d/导航/patrol.py ~/patrol.py
cd ~/ranger_ws && colcon build --packages-select ranger_mini_v3_nav2 2>&1 | tail -1
source install/setup.bash

echo "=== 1) cmd_vel_to_joints ==="
pkill -f cmd_vel_to_joints 2>/dev/null; sleep 1
nohup ros2 run ranger_mini_v3_gazebo cmd_vel_to_joints.py > /tmp/cmdvel3.log 2>&1 &
sleep 2

echo "=== 2) slam_toolbox（修复名后） ==="
pkill -f async_slam_toolbox 2>/dev/null; sleep 1
nohup ros2 launch ranger_mini_v3_nav2 slam.launch.py rviz:=false > /tmp/slam2.log 2>&1 &
sleep 10
grep -iE "error|async_slam" /tmp/slam2.log | head -3
timeout 8 ros2 topic list 2>/dev/null | grep -x "/map" && echo "SLAM_UP"

echo "=== 3) 航点巡逻 ==="
python3 -u ~/patrol.py > /tmp/patrol.log 2>&1
tail -30 /tmp/patrol.log

echo "=== 4) 保存地图 ==="
sleep 3
ros2 run nav2_map_server map_saver_cli -f /home/<user>/lab 2>&1 | tail -2
cp /home/<user>/lab.pgm /home/<user>/lab.yaml ~/ranger_ws/src/ranger_mini_v3_nav2/maps/
ls -la ~/ranger_ws/src/ranger_mini_v3_nav2/maps/ | grep lab

echo "=== 5) 地图体检 ==="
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
echo "=== MAPPING2_DONE ==="
