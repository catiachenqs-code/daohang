#!/bin/bash
# 单壳连贯终审：注入事件 → 查补丁日志 → 查 STVL 体素图 → 读全局 costmap
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 ROS_LOCALHOST_ONLY=1

echo "=== A) 确认补丁节点在跑 ==="
pgrep -af "[c]hange_costmap_patcher" | head -1

echo "=== B) 注入事件 ==="
python3 - <<'PYEOF'
import json, time, rclpy
from std_msgs.msg import String
rclpy.init()
n = rclpy.create_node('reinject_v3')
n.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
pub = n.create_publisher(String, '/navigation/change_event', 10)
time.sleep(2)
m = String()
m.data = json.dumps({"t": 1.0, "action": "spawn", "name": "pile_v3",
                     "pose": [5.5, 3.0, 0.0, 0, 0, 0], "tag": "material_pile"})
for _ in range(5):
    pub.publish(m); time.sleep(0.2)
print('EVENT_SENT pile_v3')
rclpy.shutdown()
PYEOF

sleep 3
echo "=== C) 补丁节点日志 ==="
tail -3 /tmp/patcher*.log 2>/dev/null | tail -5

echo "=== D) /change_patches 有没有数据（3 秒窗口）==="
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
while time.time() - t0 < 3:
    rclpy.spin_once(n, timeout_sec=0.1)
print(f'cloud: {len(got)} 条, width={got[:2]}')
rclpy.shutdown()
PYEOF

sleep 2
echo "=== E) 全局 costmap 料堆格 ==="
ros2 topic echo /global_costmap/costmap --once --truncate-length 200000 > /tmp/cm_v3.txt 2>&1
python3 - <<'PYEOF'
import yaml
m = next(yaml.safe_load_all(open('/tmp/cm_v3.txt')))
info, cells = m['info'], m['data']
w, h, res = info['width'], info['height'], info['resolution']
ox, oy = info['origin']['position']['x'], info['origin']['position']['y']
def cc(x, y):
    cx, cy = int((x - ox) / res), int((y - oy) / res)
    return cells[cy * w + cx] if 0 <= cx < w and 0 <= cy < h else None
pile, wall, free = cc(5.5, 3.0), cc(5.7, 1.8), cc(4.0, 3.0)
print(f'pile={pile}  wall={wall}  free={free}')
if pile and pile > 50:
    print('★★ W2 端到端——标记成功 ★★')
else:
    print('仍未落墨 (pile=%s)——STVL 收到云但不写图，需查 voxel 体素' % pile)
PYEOF
echo COHERENT_DONE
