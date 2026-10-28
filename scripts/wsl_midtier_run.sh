#!/bin/bash
# 中档真闭环编排器（2026-10-28，M3）：事件吸收 → 地图回写 → 导航受益。
# fresh 臂 = 场景事件全部落地后执行更新相（wsl_rescan_update.sh），
#           再用更新后的地图跑 patrol_a 评测。
# stale 臂 = 现行标准流（wsl_eval_run.sh 场景与导航交错、旧图导航），
#           直接调它，不在此重写：bash wsl_eval_run.sh <task> <out> <scen>。
# 用法: bash wsl_midtier_run.sh fresh [输出目录]
exec > /tmp/midtier_run.log 2>&1
ARM=$1; OUT=${2:-/mnt/d/导航/experiments/2026-10-28_中档闭环/pile_mid_fresh}
[ "$ARM" = "fresh" ] || { echo "用法: $0 fresh [out]（stale 臂用 wsl_eval_run.sh）"; exit 1; }
mkdir -p "$OUT"

source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash
# 注意：SCEN/TASK 路径解析必须在 source 之后——全新 bash 的 PATH 没有 ros2
SCEN_YAML=$(ros2 pkg prefix ranger_mini_v3_navigation)/share/ranger_mini_v3_navigation/scenarios/pile_mid.yaml
TASK_YAML=$(ros2 pkg prefix ranger_mini_v3_navigation)/share/ranger_mini_v3_navigation/tasks/patrol_a.yaml
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 ROS_LOCALHOST_ONLY=1
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-}

echo "=== 1) 清场 + 起仿真 ==="
pkill -f "[w]sl_matrix_run"; pkill -f "laboratory_sim.launch"; pkill -f "navigation.launch"
pkill -f "[i]gn gazebo"; pkill -f rviz2; pkill -f "[c]md_vel_to_joints"
pkill -f async_slam_toolbox; pkill -f "[c]hange_costmap_patcher"
rm -rf /dev/shm/fastrtps*; sleep 3
setsid ros2 launch ranger_mini_v3_gazebo laboratory_sim.launch.py \
    start_gazebo_gui:=false start_sensor_rviz:=false enable_cameras:=false \
    > /tmp/sim.log 2>&1 &
for i in $(seq 1 30); do
    sleep 5
    timeout -k 2 8 ros2 topic echo /scan_raw --once >/dev/null 2>&1 && break
done
echo "仿真就绪"

echo "=== 2) 导航栈（含 cmd_vel_to_joints；AMCL 门禁重试 ≤2） ==="
NAV_OK=0
for try in 1 2; do
    setsid ros2 launch ranger_mini_v3_nav2 navigation.launch.py rviz:=false \
        > /tmp/nav.log 2>&1 &
    NAV_PID=$!
    for i in $(seq 1 30); do
        sleep 2
        st=$(timeout -k 2 5 ros2 lifecycle get /amcl 2>/dev/null | head -1)
        case "$st" in active*) NAV_OK=1; break;; esac
    done
    [ "$NAV_OK" = "1" ] && break
    echo "nav 未就绪($st)，重启重试"
    kill $NAV_PID 2>/dev/null; pkill -f "navigation.launch"; pkill -f "[c]md_vel_to_joints"; sleep 5
done
[ "$NAV_OK" = "1" ] || { echo "NAV_STACK_FAIL"; exit 2; }
bt=$(timeout -k 2 5 ros2 lifecycle get /bt_navigator 2>/dev/null | head -1)
case "$bt" in active*) echo "NAV_UP(amcl+btk)";; *) echo "BT_NOT_ACTIVE($bt)"; exit 2;; esac

echo "=== 3) 出生点初值（复用 eval_run 模式） ==="
python3 - <<'EOF'
import rclpy, time
from geometry_msgs.msg import PoseWithCovarianceStamped
rclpy.init()
n = rclpy.create_node('initpose_spawn')
n.set_parameters([rclpy.parameter.Parameter('use_sim_time',
                                            rclpy.Parameter.Type.BOOL, True)])
pub = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
time.sleep(1.0)
for _ in range(2):
    m = PoseWithCovarianceStamped()
    m.header.frame_id = 'map'
    m.pose.pose.position.x = 2.3
    m.pose.pose.position.y = 2.4
    m.pose.pose.orientation.z = 0.3826834
    m.pose.pose.orientation.w = 0.9238795
    pub.publish(m)
    time.sleep(0.5)
print('SPAWN_INITPOSE_SENT')
rclpy.shutdown()
EOF

echo "=== 4) 场景注入（前台等全部事件+hold 完成） ==="
T_SCEN0=$(date +%s)
timeout -k 10 600 ros2 run ranger_mini_v3_navigation scenario_runner --ros-args \
    -p scenario_file:="$SCEN_YAML" > /tmp/scenario_mid.log 2>&1
rc=$?
echo "scenario rc=$rc（耗时 $(($(date +%s)-T_SCEN0))s，应含 5 个 spawn 全部 result=ok）"
grep -c '"action": "spawn"' /tmp/scenario_mid.log 2>/dev/null || true

echo "=== 5) 更新相（吸收→存图→热换图→AMCL 恢复） ==="
SAVE_PREFIX=/home/<user>/lab_mid_fresh \
    bash /mnt/d/导航/scripts/wsl_rescan_update.sh auto "$SCEN_YAML"
grep -q RESCAN_UPDATE_DONE /tmp/rescan_update.log \
    || { echo "RESCAN_FAIL"; cp /tmp/rescan_update.log "$OUT/"; exit 3; }

echo "=== 6) eval_runner：patrol_a @ 新图 ==="
ros2 run ranger_mini_v3_navigation eval_runner --ros-args \
    -p task_file:="$TASK_YAML" -p output_dir:="$OUT"

echo "=== 7) 地图正确性探针（5 事件格占据 ≥4 + 正对照） ==="
python3 - <<'PYEOF'
import os
import yaml
scen = os.popen("ros2 pkg prefix ranger_mini_v3_navigation").read().strip() \
    + '/share/ranger_mini_v3_navigation/scenarios/pile_mid.yaml'
evs = yaml.safe_load(open(scen))['events']
poses = [(e['pose'][0], e['pose'][1]) for e in evs]
m = yaml.safe_load(open('/home/<user>/lab_mid_fresh.yaml'))
ox, oy, res = m['origin'][0], m['origin'][1], m['resolution']
with open('/home/<user>/lab_mid_fresh.pgm', 'rb') as f:
    line = f.readline(); line = f.readline()
    while line.startswith(b'#'):
        line = f.readline()
    w, h = (int(v) for v in line.split()); f.readline(); data = f.read()
def occ(x, y):
    cx, cy = int((x-ox)/res), int((y-oy)/res)
    if not (0 <= cx < w and 0 <= cy < h):
        return None
    return data[cy*w+cx] < 100
hits = sum(1 for x, y in poses if occ(x, y))
wall, floor = occ(5.7, 1.8), occ(4.0, 3.0)
print(f"事件格占据 {hits}/5  正对照: 墙={wall} 空地(应为False)={floor}")
print("MAP_CORRECT_PASS" if hits >= 4 and wall else "MAP_CORRECT_FAIL")
PYEOF

echo "=== 8) 归档 ==="
cp /tmp/midtier_run.log /tmp/rescan_update.log /tmp/rescan_timings.log \
   /tmp/map_reload.log /tmp/scenario_mid.log /tmp/patrol_rescan.log \
   /tmp/slam_rescan.log /tmp/nav.log "$OUT/" 2>/dev/null
cp /home/<user>/lab_mid_fresh.pgm /home/<user>/lab_mid_fresh.yaml "$OUT/" 2>/dev/null
echo "MIDTIER_FRESH_DONE"
