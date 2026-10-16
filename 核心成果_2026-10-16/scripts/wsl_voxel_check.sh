#!/bin/bash
# 只重启导航栈（仿真不动）→ 门禁 → 补丁节点 → 注入 → 查体素图 + costmap
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 ROS_LOCALHOST_ONLY=1
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe

echo "=== 1) 只杀导航栈 ==="
pkill -f "navigation.launch" 2>/dev/null
pkill -f cmd_vel_to_joints 2>/dev/null
pkill -9 -f "[c]hange_costmap_patcher" 2>/dev/null
sleep 3

echo "=== 2) 起导航 + 门禁 ==="
setsid ros2 launch ranger_mini_v3_nav2 navigation.launch.py rviz:=false > /tmp/nav.log 2>&1 &
if timeout -k 5 180 python3 /mnt/d/导航/scripts/gate_probe.py 160; then
    echo "栈就绪"
else
    echo "门禁超时"; tail -5 /tmp/nav.log; exit 1
fi

echo "=== 3) 起补丁节点 ==="
setsid ros2 run ranger_mini_v3_navigation change_costmap_patcher > /tmp/patcher.log 2>&1 &
sleep 3

echo "=== 4) 注入事件 ==="
python3 - <<'PYEOF'
import json, time, rclpy
from std_msgs.msg import String
rclpy.init()
n = rclpy.create_node('inject_voxel')
n.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
pub = n.create_publisher(String, '/navigation/change_event', 10)
time.sleep(2)
m = String()
m.data = json.dumps({"t": 1.0, "action": "spawn", "name": "pile_voxel",
                     "pose": [5.5, 3.0, 0.0, 0, 0, 0], "tag": "material_pile"})
for _ in range(5):
    pub.publish(m); time.sleep(0.2)
print('EVENT_SENT')
rclpy.shutdown()
PYEOF
sleep 5

echo "=== 5) 查体素图话题 ==="
timeout -k 2 8 ros2 topic list 2>/dev/null | grep -i voxel
echo "--- 体素图内容 ---"
timeout -k 2 10 ros2 topic echo /global_costmap/voxel_grid --once 2>/dev/null | head -20 || echo "体素话题无数据"

echo "=== 6) costmap 料堆格 ==="
timeout -k 2 10 ros2 topic echo /global_costmap/costmap --once --truncate-length 200000 > /tmp/cm_voxel.txt 2>&1
python3 - <<'PYEOF'
import yaml
m = next(yaml.safe_load_all(open('/tmp/cm_voxel.txt')))
info, cells = m['info'], m['data']
w, h, res = info['width'], info['height'], info['resolution']
ox, oy = info['origin']['position']['x'], info['origin']['position']['y']
def cc(x, y):
    cx, cy = int((x - ox) / res), int((y - oy) / res)
    return cells[cy * w + cx] if 0 <= cx < w and 0 <= cy < h else None
pile, wall = cc(5.5, 3.0), cc(5.7, 1.8)
print(f'pile={pile} wall={wall}')
if pile and pile > 50:
    print('★★ 标记成功 ★★')
else:
    print(f'pile={pile}——体素图数据见上')
PYEOF
echo VOXEL_CHECK_DONE
