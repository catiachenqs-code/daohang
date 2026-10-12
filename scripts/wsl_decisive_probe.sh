#!/bin/bash
# 决定性探针：正确 QoS 下验证 /change_patches 有数据 + 全局 costmap 收到标记
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash
python3 - <<'EOF'
import json, time, rclpy
from rclpy.qos import qos_profile_sensor_data, QoSDurabilityPolicy, QoSProfile
from std_msgs.msg import String
from sensor_msgs.msg import PointCloud2
from nav2_msgs.msg import Costmap

rclpy.init()
n = rclpy.create_node('decisive_probe')
n.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
cloud_cnt = {'n': 0}
n.create_subscription(PointCloud2, '/change_patches',
                      lambda m: cloud_cnt.__setitem__('n', cloud_cnt['n'] + 1),
                      qos_profile_sensor_data)
cm = {}
durable = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
n.create_subscription(Costmap, '/global_costmap/costmap_raw',
                      lambda m: cm.update(msg=m), durable)

# 注入一个新事件强制新标记
pub = n.create_publisher(String, '/navigation/change_event', 10)
t0 = time.time()
sent = False
while time.time() - t0 < 25:
    rclpy.spin_once(n, timeout_sec=0.1)
    if not sent and time.time() - t0 > 2:
        m = String()
        m.data = json.dumps({"t": 99.0, "action": "spawn", "name": "pile_probe2",
                             "pose": [5.5, 3.0, 0.0, 0.0, 0.0, 0.0],
                             "tag": "material_pile"})
        pub.publish(m); sent = True; print('事件已注入 t+2s')
    if cm and time.time() - t0 > 12:
        break
print(f'cloud 消息数: {cloud_cnt["n"]}')
print(f'costmap_raw 收到: {"msg" in cm}')
if 'msg' in cm:
    m = cm['msg']
    res = m.metadata.resolution
    ox, oy = m.metadata.origin.position.x, m.metadata.origin.position.y
    def cc(x, y):
        cx, cy = int((x - ox) / res), int((y - oy) / res)
        return m.data[cy * m.metadata.size_x + cx] if 0 <= cx < m.metadata.size_x and 0 <= cy < m.metadata.size_y else None
    print(f'cost@pile(5.5,3.0)={cc(5.5,3.0)} cost@(4.0,3.0)={cc(4.0,3.0)}')
rclpy.shutdown()
EOF
echo PROBE_DONE
