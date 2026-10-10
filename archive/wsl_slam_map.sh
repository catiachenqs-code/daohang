#!/bin/bash
# SLAM 自动建图一条龙：QoS探测 → cmd_vel转换器 → slam_toolbox → 航点巡逻 → 存图
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash

echo "=== 0) /scan best_effort 探测 ==="
python3 - <<'EOF'
import rclpy, time
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
rclpy.init()
n = rclpy.create_node('scan_probe')
cnt = [0]
n.create_subscription(LaserScan, '/scan', lambda m: cnt.__setitem__(0, cnt[0]+1), qos_profile_sensor_data)
end = time.time() + 6
while time.time() < end and cnt[0] < 5:
    rclpy.spin_once(n, timeout_sec=0.2)
print(f'SCAN_PROBE={cnt[0]}条/6s')
rclpy.shutdown()
EOF

echo "=== 1) cmd_vel_to_joints ==="
pkill -f cmd_vel_to_joints 2>/dev/null
sleep 1
nohup ros2 run ranger_mini_v3_gazebo cmd_vel_to_joints.py > /tmp/cmdvel.log 2>&1 &
sleep 2

echo "=== 2) slam_toolbox ==="
pkill -f online_async 2>/dev/null
sleep 1
nohup ros2 launch ranger_mini_v3_nav2 slam.launch.py rviz:=false > /tmp/slam.log 2>&1 &
sleep 10
timeout 8 ros2 topic list 2>/dev/null | grep -E "^/map$|slam" && echo "SLAM_UP"

echo "=== 3) 航点巡逻（约4-6分钟） ==="
python3 /mnt/d/导航/patrol.py 2>&1 | tail -22

echo "=== 4) 保存地图 ==="
sleep 3
ros2 run nav2_map_server map_saver_cli -f /home/<user>/lab 2>&1 | tail -3
cp /home/<user>/lab.pgm /home/<user>/lab.yaml ~/ranger_ws/src/ranger_mini_v3_nav2/maps/
ls -la ~/ranger_ws/src/ranger_mini_v3_nav2/maps/

echo "=== 5) 地图体检 ==="
python3 - <<'EOF'
with open('/home/<user>/lab.pgm','rb') as f:
    magic=f.readline().strip(); dims=f.readline()
    while dims.startswith(b'#'): dims=f.readline()
    w,h=(int(v) for v in dims.split()); f.readline()
    data=f.read()
occ=sum(1 for v in data if v==0); free=sum(1 for v in data if v==254)
print(f'尺寸: {w}x{h} 分辨率0.05 → 覆盖 {w*0.05:.1f}x{h*0.05:.1f} m')
print(f'占用像素: {occ} ({100*occ/(w*h):.1f}%)  空闲: {free} ({100*free/(w*h):.1f}%)')
EOF
cat ~/ranger_ws/src/ranger_mini_v3_nav2/maps/lab.yaml
echo "=== MAPPING_DONE ==="
