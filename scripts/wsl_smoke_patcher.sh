#!/bin/bash
# W2 轻档冒烟：起栈+补丁节点 → 发一个 spawn 事件 → 断言全局 costmap 在料堆
# 位置被标记(cost>0) → 再发 delete → 断言 ~10s 内衰减消失。全程不动机器人。
exec > /tmp/smoke_patcher.log 2>&1
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-}
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 ROS_LOCALHOST_ONLY=1

echo "=== 0) 清场 ==="
pkill -f "[w]sl_matrix_run"; pkill -f "[w]sl_batch_queue"
pkill -f "laboratory_sim.launch"; pkill -f "navigation.launch"
pkill -f "[i]gn gazebo"; pkill -f rviz2; pkill -f cmd_vel_to_joints
sleep 3

echo "=== 1) 起仿真 ==="
setsid ros2 launch ranger_mini_v3_gazebo laboratory_sim.launch.py \
    start_gazebo_gui:=true   # 无头渲染坏（2026-10-12 定位），GUI 模式健康 start_sensor_rviz:=false enable_cameras:=false \
    > /tmp/sim.log 2>&1 &
for i in $(seq 1 30); do
    sleep 5
    timeout -k 2 8 ros2 topic echo /scan_raw --once >/dev/null 2>&1 && break
done

echo "=== 2) 起导航（AMCL 一激活就发出生点初值解锁 map->odom，再等 bt_navigator） ==="
sent_init=""
for try in 1 2 3; do
    setsid ros2 launch ranger_mini_v3_nav2 navigation.launch.py rviz:=false \
        > /tmp/nav.log 2>&1 &
    for i in $(seq 1 60); do
        sleep 2
        st=$(timeout -k 2 5 ros2 lifecycle get /amcl 2>/dev/null | head -1)
        bt=$(timeout -k 2 5 ros2 lifecycle get /bt_navigator 2>/dev/null | head -1)
        if [ -z "$sent_init" ]; then
            case "$st" in active*)
                python3 /mnt/d/导航/scripts/early_initpose.py >/dev/null 2>&1 && sent_init=1 && echo "初值已发";;
            esac
        fi
        case "$st:$bt" in active*:active*) break 2;; esac
    done
    pkill -f "navigation.launch"; pkill -f cmd_vel_to_joints; sleep 5
done
case "$st:$bt" in active*:active*) echo "栈就绪";; *) echo "栈未就绪: $st / $bt"; exit 1;; esac

echo "=== 3) 起补丁节点 ==="
setsid ros2 run ranger_mini_v3_navigation change_costmap_patcher \
    > /tmp/patcher.log 2>&1 &
sleep 3

echo "=== 4) 发 spawn 事件（5.5, 3.0 —— 门洞附近，机器人西侧） ==="
python3 - <<'PYEOF'
import json, time, rclpy
from std_msgs.msg import String
rclpy.init()
n = rclpy.create_node('event_injector')
n.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
pub = n.create_publisher(String, '/navigation/change_event', 10)
time.sleep(1.0)   # 等订阅建立
m = String()
m.data = json.dumps({"t": 20.0, "action": "spawn", "model": "rebar_mesh_5x5",
                     "name": "pile_smoke", "pose": [5.5, 3.0, 0.0, 0.0, 0.0, 0.0],
                     "tag": "material_pile"})
for _ in range(3):
    pub.publish(m); time.sleep(0.3)
print('EVENT_SENT')
rclpy.shutdown()
PYEOF
sleep 6   # 2Hz 发布 × 数帧 + costmap 更新

echo "=== 5) 断言：全局 costmap 在 (5.5,3.0) 被标记 ==="
python3 - <<'PYEOF'
import math, time, rclpy
from nav2_msgs.msg import Costmap
rclpy.init()
n = rclpy.create_node('cm_probe')
n.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
got = {}
def on_cm(msg):
    got['msg'] = msg
n.create_subscription(Costmap, '/global_costmap/costmap', on_cm, 1)
end = time.time() + 12
while time.time() < end and 'msg' not in got:
    rclpy.spin_once(n, timeout_sec=0.2)
if 'msg' not in got:
    print('NO_COSTMAP'); raise SystemExit(1)
m = got['msg']
res = m.metadata.resolution
ox, oy = m.metadata.origin.position.x, m.metadata.origin.position.y
def cell_cost(x, y):
    cx = int((x - ox) / res); cy = int((y - oy) / res)
    if 0 <= cx < m.metadata.size_x and 0 <= cy < m.metadata.size_y:
        return m.data[cy * m.metadata.size_x + cx]
    return None
c_center = cell_cost(5.5, 3.0)
c_near = cell_cost(5.5 + 0.25, 3.0)
c_free = cell_cost(4.0, 3.0)
print(f'cost@pile={c_center} cost@+0.25m={c_near} cost@free(4.0,3.0)={c_free}')
assert c_center is not None and c_center > 50, '中心未被标记！'
assert c_near is not None and c_near > 50, '膨胀圈未被标记！'
print('SMOKE_MARK_OK')
rclpy.shutdown()
PYEOF
[ $? -ne 0 ] && { echo "标记断言失败"; tail -20 /tmp/patcher.log; tail -20 /tmp/nav.log | grep -i stvl; exit 1; }

echo "=== 6) 发 delete 事件 → 断言衰减消失 ==="
python3 - <<'PYEOF'
import json, time, rclpy
from std_msgs.msg import String
rclpy.init()
n = rclpy.create_node('event_injector2')
n.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
pub = n.create_publisher(String, '/navigation/change_event', 10)
time.sleep(1.0)
m = String()
m.data = json.dumps({"t": 60.0, "action": "delete", "name": "pile_smoke",
                     "tag": "material_pile"})
for _ in range(3):
    pub.publish(m); time.sleep(0.3)
print('DELETE_SENT')
rclpy.shutdown()
PYEOF
sleep 15   # voxel_decay 5s + 更新周期
python3 - <<'PYEOF'
import time, rclpy
from nav2_msgs.msg import Costmap
rclpy.init()
n = rclpy.create_node('cm_probe2')
n.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
got = {}
n.create_subscription(Costmap, '/global_costmap/costmap', lambda m: got.update(msg=m), 1)
end = time.time() + 12
while time.time() < end and 'msg' not in got:
    rclpy.spin_once(n, timeout_sec=0.2)
m = got['msg']
res = m.metadata.resolution
ox, oy = m.metadata.origin.position.x, m.metadata.origin.position.y
cx = int((5.5 - ox) / res); cy = int((3.0 - oy) / res)
c = m.data[cy * m.metadata.size_x + cx]
print(f'删除后 cost@pile={c}')
assert c == 0, '删除后未衰减！'
print('SMOKE_DECAY_OK')
rclpy.shutdown()
PYEOF
echo "SMOKE_ALL_PASS"
