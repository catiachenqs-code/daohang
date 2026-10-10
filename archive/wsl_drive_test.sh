#!/bin/bash
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash

echo "=== 1) slam_toolbox 实际可执行名 ==="
ls /opt/ros/humble/lib/slam_toolbox/

echo ""
echo "=== 2) 驱动链隔离测试 ==="
nohup ros2 run ranger_mini_v3_gazebo cmd_vel_to_joints.py > /tmp/cmdvel2.log 2>&1 &
sleep 2

echo "--- 起始真值位置 ---"
timeout 8 ros2 topic echo /ground_truth/odom --once 2>/dev/null | grep -A3 "position:" | head -4

echo "--- 发前进指令 0.2m/s x 6s ---"
python3 - <<'EOF'
import rclpy, time
from geometry_msgs.msg import Twist
rclpy.init()
n = rclpy.create_node('drive_test')
pub = n.create_publisher(Twist, '/cmd_vel', 10)
t = Twist(); t.linear.x = 0.2
end = time.time() + 6
while time.time() < end:
    pub.publish(t)
    rclpy.spin_once(n, timeout_sec=0.05)
pub.publish(Twist())
rclpy.shutdown()
print('指令发送完毕')
EOF

echo "--- 6秒后真值位置 ---"
timeout 8 ros2 topic echo /ground_truth/odom --once 2>/dev/null | grep -A3 "position:" | head -4

echo ""
echo "=== 3) 底盘链日志 ==="
tail -6 /tmp/cmdvel2.log
echo ""
echo "=== 4) 轮子话题存在性 ==="
timeout 8 ros2 topic list 2>/dev/null | grep -E "wheel_joint/cmd_vel|steering" | head -6
pkill -f cmd_vel_to_joints 2>/dev/null
