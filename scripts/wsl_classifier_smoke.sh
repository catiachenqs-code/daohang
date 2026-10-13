#!/bin/bash
# 语义分档冒烟：注入 off_path / block_path / block_corridor 三类事件，
# 验证分类器正确决策（off_path 不标记，block_* 标记）。
exec > /tmp/classifier_smoke.log 2>&1
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 ROS_LOCALHOST_ONLY=1

echo "=== 1) 清场 + 起补丁节点 ==="
pkill -9 -f "[c]hange_costmap_patcher" 2>/dev/null
sleep 1
setsid ros2 run ranger_mini_v3_navigation change_costmap_patcher \
    > /tmp/patcher.log 2>&1 &
sleep 3

echo "=== 2) 注入三类事件 ==="
python3 - <<'PYEOF'
import json, time, rclpy
from std_msgs.msg import String
rclpy.init()
n = rclpy.create_node('classifier_test')
n.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
pub = n.create_publisher(String, '/navigation/change_event', 10)
time.sleep(2)

events = [
    ("off_path", {"t": 1, "action": "spawn", "name": "pile_far",
                  "pose": [10.9, 5.0, 0, 0, 0, 0], "tag": "material_pile"}),
    ("block_path", {"t": 2, "action": "spawn", "name": "pile_mid",
                    "pose": [8.2, 1.4, 0, 0, 0, 0], "tag": "material_pile"}),
    ("block_corridor", {"t": 3, "action": "spawn", "name": "pile_door",
                        "pose": [5.7, 3.35, 0, 0, 0, 0], "tag": "material_pile"}),
    ("delete", {"t": 4, "action": "delete", "name": "pile_far",
                "tag": "material_pile"}),
]
for label, ev in events:
    m = String()
    m.data = json.dumps(ev)
    pub.publish(m)
    print(f'注入 [{label}] {ev["name"]}')
    time.sleep(1)

time.sleep(2)
rclpy.shutdown()
PYEOF

sleep 3
echo "=== 3) 分类器日志 ==="
grep -E "分类|跳过|补丁" /tmp/patcher.log

echo "=== 4) 点云内容（应只有 pile_mid + pile_door，pile_far 被跳过）==="
python3 - <<'PYEOF'
import time, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
rclpy.init()
n = rclpy.create_node('cloud_check')
n.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
got = []
n.create_subscription(PointCloud2, '/change_patches', lambda m: got.append(m.width), qos_profile_sensor_data)
t0 = time.time()
while time.time() - t0 < 5 and not got:
    rclpy.spin_once(n, timeout_sec=0.1)
print(f'cloud width={got[:2]} (期望 34=2堆×17点)')
assert got and got[0] == 34, f'预期 34 点（2堆），实际 {got[:2]}'
print('CLASSIFIER_SMOKE_PASS')
rclpy.shutdown()
PYEOF
echo CLASSIFIER_SMOKE_DONE
