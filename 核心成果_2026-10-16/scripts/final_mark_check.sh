#!/bin/bash
# 终局验证：注入事件 → 等 STVL 落墨 → 读全局 costmap 料堆格
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 ROS_LOCALHOST_ONLY=1

python3 - <<'PYEOF'
import json, time, rclpy
from std_msgs.msg import String
rclpy.init()
n = rclpy.create_node('reinject_final')
n.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
pub = n.create_publisher(String, '/navigation/change_event', 10)
time.sleep(2)
m = String()
m.data = json.dumps({"t": 1.0, "action": "spawn", "name": "pile_final",
                     "pose": [5.5, 3.0, 0.0, 0, 0, 0], "tag": "material_pile"})
for _ in range(3):
    pub.publish(m); time.sleep(0.3)
print('事件已注入 pile_final')
rclpy.shutdown()
PYEOF
sleep 8   # 2Hz×8s 发布 + costmap 更新周期(1.2s)

timeout -k 2 10 ros2 topic echo /global_costmap/costmap --once --truncate-length 200000 > /tmp/cm_final.txt 2>&1
python3 - <<'PYEOF'
import yaml
m = next(yaml.safe_load_all(open('/tmp/cm_final.txt')))
info, cells = m['info'], m['data']
w, h, res = info['width'], info['height'], info['resolution']
ox, oy = info['origin']['position']['x'], info['origin']['position']['y']
def cc(x, y):
    cx, cy = int((x - ox) / res), int((y - oy) / res)
    return cells[cy * w + cx] if 0 <= cx < w and 0 <= cy < h else None
pile, near, wall = cc(5.5, 3.0), cc(5.75, 3.0), cc(5.7, 1.8)
print(f"料堆格={pile} 膨胀圈={near} 隔断墙参照={wall}")
assert pile is not None and pile > 50, "仍未标记！"
print("★ 标记成功——W2 轻档端到端打通 ★")
PYEOF
echo FINAL_CHECK_DONE
