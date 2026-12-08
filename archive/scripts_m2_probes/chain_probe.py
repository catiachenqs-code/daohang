#!/usr/bin/env python3
"""端到端标记链路体检 v2：60s 发现窗口 + 事件重注入 + 20s 复看。

今天 DDS 的规律：常驻参与者稳、新生进程发现随机慢——所有判定都给足窗口。
"""
import json
import time

import rclpy
from nav2_msgs.msg import Costmap
from rclpy.qos import (QoSDurabilityPolicy, QoSProfile,
                       QoSReliabilityPolicy, qos_profile_sensor_data)
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String

rclpy.init()
n = rclpy.create_node("chain_probe")
n.set_parameters([rclpy.parameter.Parameter(
    "use_sim_time", rclpy.Parameter.Type.BOOL, True)])

clouds, cms = [], []

n.create_subscription(PointCloud2, "/change_patches",
                      lambda m: clouds.append(m.width),
                      qos_profile_sensor_data)

tl = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
n.create_subscription(Costmap, "/global_costmap/costmap",
                      lambda m: cms.append(m), tl)

ep = n.create_publisher(String, "/navigation/change_event", 10)

t0 = time.time()
while time.time() - t0 < 60:
    rclpy.spin_once(n, timeout_sec=0.1)

print(f"① 60s 发现窗口: /change_patches {len(clouds)} 条 "
      f"(width 样例 {clouds[:2]}), costmap {len(cms)} 条")

# 重注入事件（补丁若活着会重新标记）
em = String()
em.data = json.dumps({"t": 1.0, "action": "spawn", "name": "probe_rehook",
                      "pose": [5.5, 3.0, 0.0, 0, 0, 0],
                      "tag": "material_pile"})
for _ in range(3):
    ep.publish(em)
    time.sleep(0.3)
print("② 事件已重注入，再等 20s …")

t0 = time.time()
while time.time() - t0 < 20:
    rclpy.spin_once(n, timeout_sec=0.1)

print(f"③ 复看: /change_patches {len(clouds)} 条, costmap {len(cms)} 条")
if cms:
    m = cms[-1]
    res = m.metadata.resolution
    ox, oy = m.metadata.origin.position.x, m.metadata.origin.position.y

    def cc(x, y):
        cx, cy = int((x - ox) / res), int((y - oy) / res)
        if 0 <= cx < m.metadata.size_x and 0 <= cy < m.metadata.size_y:
            return m.data[cy * m.metadata.size_x + cx]
        return None

    print(f"④ cost@料堆(5.5,3.0)={cc(5.5, 3.0)} "
          f"cost@膨胀圈(5.75,3.0)={cc(5.75, 3.0)} "
          f"cost@空地(4.0,3.0)={cc(4.0, 3.0)}")
rclpy.shutdown()
