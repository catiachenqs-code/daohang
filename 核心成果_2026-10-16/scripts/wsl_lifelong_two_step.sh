#!/bin/bash
# W2 中档两步法：mapping 建底图 → 序列化 → lifelong 续建 → 变化注入 → 验证
exec > /tmp/lifelong_two_step.log 2>&1
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 ROS_LOCALHOST_ONLY=1
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-}

echo "=== 第 1 步：清场 ==="
pkill -f "laboratory_sim.launch"; pkill -f "[i]gn gazebo"
pkill -f async_slam_toolbox; pkill -f "[n]avigation.launch"; sleep 3

echo "=== 第 2 步：起仿真 ==="
setsid ros2 launch ranger_mini_v3_gazebo laboratory_sim.launch.py \
    start_gazebo_gui:=false start_sensor_rviz:=false enable_cameras:=false \
    > /tmp/sim.log 2>&1 &
for i in $(seq 1 30); do
    sleep 5
    timeout -k 2 8 ros2 topic echo /scan_raw --once >/dev/null 2>&1 && break
done
echo "仿真就绪"

ros2 run ranger_mini_v3_gazebo cmd_vel_to_joints.py > /tmp/cmdvel.log 2>&1 &
echo "=== 第 3 步：mapping 模式建底图 ==="
setsid ros2 launch ranger_mini_v3_nav2 slam.launch.py rviz:=false \
    > /tmp/slam_mapping.log 2>&1 &
sleep 10
timeout -k 2 8 ros2 topic list 2>/dev/null | grep -qx "/map" && echo "MAPPING_UP"

echo "=== 第 4 步：巡逻建图 ==="
cp /mnt/d/导航/scripts/patrol.py ~/patrol.py
setsid python3 -u ~/patrol.py > /tmp/patrol_1st.log 2>&1 &
for i in $(seq 1 200); do
    grep -q "PATROL_DONE" /tmp/patrol_1st.log 2>/dev/null && break
    sleep 5
done
sleep 3
pkill -9 -f "python3 -u ~/patrol.py" 2>/dev/null
echo "巡逻完成（底图已建）"

echo "=== 第 5 步：序列化 pose graph ==="
python3 - <<'PYEOF'
import time, rclpy
from slam_toolbox.srv import SerializePoseGraph
rclpy.init()
n = rclpy.create_node('serializer')
cli = n.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
req = SerializePoseGraph.Request()
req.filename = '/home/<user>/lab_lifelong_base'
req.format = 'DATA'
if not cli.wait_for_service(timeout_sec=10):
    print('SERIALIZE_SERVICE_NOT_FOUND')
else:
    fut = cli.call_async(req)
    t0 = time.time()
    while not fut.done() and time.time() - t0 < 15:
        rclpy.spin_once(n, timeout_sec=0.2)
    if fut.done():
        print(f'SERIALIZED: {fut.result()}')
    else:
        print('SERIALIZE_TIMEOUT')
rclpy.shutdown()
PYEOF
ls -la /home/<user>/lab_lifelong_base* 2>/dev/null || echo "序列化文件不存在！"

echo "=== 第 6 步：切换到 lifelong 模式（加载序列化图） ==="
# 先更新配置：启用 map_file_name
sed -i 's|    # map_file_name: /home/<user>/lab_lifelong|    map_file_name: /home/<user>/lab_lifelong_base|' \
    /home/<user>/ranger_ws/install/ranger_mini_v3_nav2/share/ranger_mini_v3_nav2/config/slam_toolbox_lifelong.yaml
sed -i 's|    # map_start_pose|    map_start_pose|' \
    /home/<user>/ranger_ws/install/ranger_mini_v3_nav2/share/ranger_mini_v3_nav2/config/slam_toolbox_lifelong.yaml
sed -i 's|    # map_start_at_dock|    map_start_at_dock|' \
    /home/<user>/ranger_ws/install/ranger_mini_v3_nav2/share/ranger_mini_v3_nav2/config/slam_toolbox_lifelong.yaml

# 杀 mapping 模式的 slam_toolbox
pkill -f async_slam_toolbox; sleep 3

# 起 lifelong 模式
setsid ros2 launch ranger_mini_v3_nav2 slam_lifelong.launch.py rviz:=false \
    > /tmp/slam_lifelong.log 2>&1 &
sleep 10
timeout -k 2 8 ros2 topic list 2>/dev/null | grep -qx "/map" && echo "LIFELONG_UP"

echo "=== 第 7 步：注入料堆事件 ==="
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \n    "{filename: /home/<user>/lab_lifelong_base}" 2>&1 | tail -3
ls -la /home/<user>/lab_lifelong_base* 2>/dev/null || echo "序列化文件不存在！"

echo "=== 第 8 步：再巡逻（让 lifelong 吸收变化） ==="
setsid python3 -u ~/patrol.py > /tmp/patrol_2nd.log 2>&1 &
for i in $(seq 1 200); do
    grep -q "PATROL_DONE" /tmp/patrol_2nd.log 2>/dev/null && break
    sleep 5
done
sleep 3
pkill -9 -f "python3 -u ~/patrol.py" 2>/dev/null
echo "第二圈巡逻完成"

echo "=== 第 9 步：保存并验证 lifelong 底图 ==="
ros2 run nav2_map_server map_saver_cli -f /home/<user>/lab_lifelong 2>&1 | tail -1
python3 - <<'PYEOF'
import yaml
m = yaml.safe_load(open('/home/<user>/lab_lifelong.yaml'))
ox, oy = m['origin'][0], m['origin'][1]
res = m['resolution']
with open('/home/<user>/lab_lifelong.pgm', 'rb') as f:
    magic = f.readline()
    line = f.readline()
    while line.startswith(b'#'):
        line = f.readline()
    w, h = (int(v) for v in line.split())
    f.readline()
    data = f.read()
from collections import Counter
cnt = Counter(data)
occ = sum(v for k, v in cnt.items() if k < 100)
free = cnt.get(254, 0)
unk = cnt.get(205, 0)
print(f'图幅: {w}x{h}  占据: {occ}  自由: {free}  未知: {unk}')
def cc(x, y):
    cx, cy = int((x - ox) / res), int((y - oy) / res)
    if 0 <= cx < w and 0 <= cy < h:
        return data[cy * w + cx]
    return None
print(f'门洞({5.7},{3.35}): {cc(5.7, 3.35)}')
print(f'隔断墙({5.7},{1.8}): {cc(5.7, 1.8)}')
print(f'空地({4.0},{3.0}): {cc(4.0, 3.0)}')
print(f'出生点({2.3},{2.4}): {cc(2.3, 2.4)}')
if occ > 50 and free > 1000:
    print('TWO_STEP_PASS（底图有实质内容）')
else:
    print(f'TWO_STEP_FAIL（底图过空: occ={occ}, free={free}）')
PYEOF
echo TWO_STEP_DONE
