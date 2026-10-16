#!/bin/bash
# 诊断：仿真时钟速率 / AMCL 是否在出位姿 / scan 是否在流
source /opt/ros/humble/setup.bash
a=$(timeout 6 ros2 topic echo /clock --once --field clock.sec 2>/dev/null)
t0=$(date +%s.%N)
sleep 4
b=$(timeout 6 ros2 topic echo /clock --once --field clock.sec 2>/dev/null)
t1=$(date +%s.%N)
python3 -c "print(f'clock: sim {float('$a')} -> {float('$b')}, wall {float('$t1')-float('$t0'):.1f}s, RTF={(float('$b')-float('$a'))/(float('$t1')-float('$t0')):.2f}')"

echo "--- /amcl_pose (5s) ---"
timeout 5 ros2 topic echo /amcl_pose --once 2>/dev/null | grep -m1 -A2 "position:" || echo AMCL_SILENT

echo "--- /scan rate (sensor QoS python, 3s) ---"
python3 - <<'EOF'
import time, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
rclpy.init()
n = rclpy.create_node('scan_probe')
n.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
cnt = {'n': 0}
n.create_subscription(LaserScan, '/scan', lambda m: cnt.__setitem__('n', cnt['n']+1),
                      qos_profile_sensor_data)
t0 = time.time()
while time.time() - t0 < 3:
    rclpy.spin_once(n, timeout_sec=0.1)
print(f"scan: {cnt['n']} msgs in 3s wall = {cnt['n']/3:.1f} Hz (wall)")
rclpy.shutdown()
EOF

echo "--- nav.log amcl 行 ---"
grep -i "amcl" /tmp/nav.log | tail -5
echo DIAG_DONE
