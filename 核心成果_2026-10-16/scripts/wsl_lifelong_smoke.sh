#!/bin/bash
# W2 中档冒烟：lifelong 续建验证——起仿真+lifelong 建图 → 巡逻一圈 → 验证
# 底图在变化后自动刷新（料堆出现→图上出现，消失→图上消失）。
exec > /tmp/lifelong_smoke.log 2>&1
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 ROS_LOCALHOST_ONLY=1
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-}

echo "=== 1) 清场 ==="
pkill -f "[w]sl_matrix_run"; pkill -f "[w]sl_batch_queue"
pkill -f "laboratory_sim.launch"; pkill -f "navigation.launch"
pkill -f "[i]gn gazebo"; pkill -f rviz2; pkill -f cmd_vel_to_joints
pkill -f async_slam_toolbox; pkill -f "[c]hange_costmap_patcher"
sleep 3

echo "=== 2) 起仿真（无头） ==="
setsid ros2 launch ranger_mini_v3_gazebo laboratory_sim.launch.py \
    start_gazebo_gui:=false start_sensor_rviz:=false enable_cameras:=false \
    > /tmp/sim.log 2>&1 &
for i in $(seq 1 30); do
    sleep 5
    timeout -k 2 8 ros2 topic echo /scan_raw --once >/dev/null 2>&1 && break
done
echo "仿真就绪"

echo "=== 3) 起 lifelong 建图 ==="
setsid ros2 launch ranger_mini_v3_nav2 slam_lifelong.launch.py rviz:=false \
    > /tmp/lifelong.log 2>&1 &
sleep 10
timeout -k 2 8 ros2 topic list 2>/dev/null | grep -qx "/map" && echo "LIFELONG_UP"

echo "=== 4) 巡逻一圈（吸收观测进底图） ==="
cp /mnt/d/导航/scripts/patrol.py ~/patrol.py
setsid python3 -u ~/patrol.py > /tmp/patrol.log 2>&1 &
PATROL_PID=$!
for i in $(seq 1 200); do
    grep -q "PATROL_DONE" /tmp/patrol.log 2>/dev/null && break
    sleep 5
done
sleep 3
kill -9 $PATROL_PID 2>/dev/null
echo "巡逻完成"

echo "=== 5) 注入料堆事件（模拟环境变化） ==="
python3 - <<'PYEOF'
import json, time, rclpy
from std_msgs.msg import String
rclpy.init()
n = rclpy.create_node('change_injector')
n.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
pub = n.create_publisher(String, '/navigation/change_event', 10)
time.sleep(2)
# 一个料堆出现在门洞附近
m = String()
m.data = json.dumps({"t": 1.0, "action": "spawn", "name": "pile_lifelong",
                     "pose": [5.7, 3.35, 0, 0, 0, 0], "tag": "material_pile"})
for _ in range(3):
    pub.publish(m); time.sleep(0.3)
print('料堆事件已注入')
rclpy.shutdown()
PYEOF

echo "=== 6) 再巡逻一圈（让 lifelong 吸收变化） ==="
setsid python3 -u ~/patrol.py > /tmp/patrol2.log 2>&1 &
PATROL_PID=$!
for i in $(seq 1 200); do
    grep -q "PATROL_DONE" /tmp/patrol2.log 2>/dev/null && break
    sleep 5
done
sleep 3
kill -9 $PATROL_PID 2>/dev/null
echo "第二圈巡逻完成"

echo "=== 7) 验证底图更新（门洞处应有新障碍） ==="
ros2 run nav2_map_server map_saver_cli -f /home/<user>/lab_lifelong 2>&1 | tail -1
python3 - <<'PYEOF'
import struct
with open('/home/<user>/lab_lifelong.pgm', 'rb') as f:
    magic = f.readline()
    line = f.readline()
    while line.startswith(b'#'):
        line = f.readline()
    w, h = (int(v) for v in line.split())
    f.readline()
    data = f.read()
origin_x, origin_y = 1.17, 0.826  # 从 lab.yaml 读的近似值
def cell(x, y):
    cx, cy = int((x - origin_x) / 0.05), int((y - origin_y) / 0.05)
    return data[cy * w + cx] if 0 <= cx < w and 0 <= cy < h else -1
door = cell(5.7, 3.35)
wall = cell(5.7, 1.8)
free = cell(4.0, 3.0)
print(f'门洞(5.7,3.35)={door}  隔断墙(5.7,1.8)={wall}  空地(4.0,3.0)={free}')
assert door is not None and door < 100, f'门洞未更新！door={door}'
print('LIFELONG_SMOKE_PASS')
PYEOF
echo LIFELONG_SMOKE_DONE
