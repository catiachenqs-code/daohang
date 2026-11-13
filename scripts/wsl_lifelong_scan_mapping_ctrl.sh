#!/bin/bash
# 映射模式对照实验（2026-11-12，界定中档冒烟 FAIL 的范围）：
# 与 wsl_lifelong_smoke.sh 唯一差别 = 用 slam.launch.py（mode: mapping）而非
# lifelong。同场景（pile_lifelong_scan）、同巡逻、同断言。
# 判读：
#   mapping PASS + lifelong FAIL → 问题锁定在 lifelong 模式的新观测吸收
#   mapping FAIL → 问题在更底层（地图发布/scan 链路），与档位模式无关
# 判定：ABSORB_SPAWN_PASS / ABSORB_SPAWN_FAIL（同冒烟口径，含正对照）
exec > /tmp/mapping_ctrl.log 2>&1
D=/mnt/d/导航
OUT=$D/experiments/2026-11-11_夜批/mapping_ctrl
mkdir -p "$OUT"
PILE_X=5.9; PILE_Y=2.4
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 ROS_LOCALHOST_ONLY=1
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-}

echo "=== 1) 清场 ==="
pkill -f "laboratory_sim.launch"; pkill -f "navigation.launch"; pkill -f "[i]gn gazebo"
pkill -f rviz2; pkill -f "[c]md_vel_to_joints"; pkill -f async_slam_toolbox
pkill -f "[c]hange_costmap_patcher"; rm -rf /dev/shm/fastrtps*; sleep 3

echo "=== 2) 仿真 + cmd_vel_to_joints ==="
setsid ros2 launch ranger_mini_v3_gazebo laboratory_sim.launch.py \
    start_gazebo_gui:=false start_sensor_rviz:=false enable_cameras:=false \
    > /tmp/sim.log 2>&1 &
for i in $(seq 1 30); do
    sleep 5
    timeout -k 2 8 ros2 topic echo /scan_raw --once >/dev/null 2>&1 && break
done
setsid ros2 run ranger_mini_v3_gazebo cmd_vel_to_joints.py > /tmp/cmdvel.log 2>&1 &
sleep 3

echo "=== 3) mapping 模式建图（对照的关键差异） ==="
setsid ros2 launch ranger_mini_v3_nav2 slam.launch.py rviz:=false \
    > /tmp/slam_mapping.log 2>&1 &
sleep 10
timeout -k 2 8 ros2 topic list 2>/dev/null | grep -qx "/map" && echo "MAPPING_UP"

run_patrol() {
    cp /mnt/d/导航/scripts/patrol.py ~/patrol.py
    setsid python3 -u ~/patrol.py > /tmp/$1 2>&1 &
    local pid=$!
    for i in $(seq 1 200); do
        grep -q "PATROL_DONE" /tmp/$1 2>/dev/null && break
        sleep 5
    done
    sleep 3
    kill -9 $pid 2>/dev/null
    echo "巡逻完成($1)"
}

echo "=== 4) 巡逻1 建底图 ==="
run_patrol patrol1.log

echo "=== 5) 真实 spawn 料堆 ==="
SCEN_DIR=$(ros2 pkg prefix ranger_mini_v3_navigation)/share/ranger_mini_v3_navigation/scenarios
timeout -k 5 150 ros2 run ranger_mini_v3_navigation scenario_runner --ros-args \
    -p scenario_file:=$SCEN_DIR/pile_lifelong_scan.yaml > /tmp/scen_spawn.log 2>&1
grep -q '"result": "ok"' /tmp/scen_spawn.log && echo "SPAWN_OK" || echo "SPAWN_CHECK_LOG"

echo "=== 6) 巡逻2 吸收 ==="
run_patrol patrol2.log

echo "=== 7) 存图 + 断言（同冒烟口径） ==="
timeout -k 5 90 ros2 run nav2_map_server map_saver_cli -f /home/<user>/lab_mapping_ctrl 2>&1 | tail -1
PILE_X=$PILE_X PILE_Y=$PILE_Y python3 - <<'PYEOF'
import os, re, yaml
from collections import Counter
px, py = float(os.environ['PILE_X']), float(os.environ['PILE_Y'])
m = yaml.safe_load(open('/home/<user>/lab_mapping_ctrl.yaml'))
ox, oy, res = m['origin'][0], m['origin'][1], m['resolution']
with open('/home/<user>/lab_mapping_ctrl.pgm', 'rb') as f:
    line = f.readline(); line = f.readline()
    while line.startswith(b'#'):
        line = f.readline()
    w, h = (int(v) for v in line.split()); f.readline(); data = f.read()
cnt = Counter(data)
print(f"图幅{w}x{h} occ={sum(v for k, v in cnt.items() if k < 100)} "
      f"free={cnt.get(254, 0)} unk={cnt.get(205, 0)}")
def occ9(x, y):
    cx, cy = int((x - ox) / res), int((y - oy) / res)
    return sum(1 for dx in (-1, 0, 1) for dy in (-1, 0, 1)
               if 0 <= cx + dx < w and 0 <= cy + dy < h
               and data[(cy + dy) * w + cx + dx] < 100)
def n5(x, y):
    cx, cy = int((x - ox) / res), int((y - oy) / res)
    return sum(1 for dx in (-2, -1, 0, 1, 2) for dy in (-2, -1, 0, 1, 2)
               if 0 <= cx + dx < w and 0 <= cy + dy < h
               and data[(cy + dy) * w + cx + dx] < 100)
west, part, floor = n5(1.3, 3.0), n5(5.7, 2.1), n5(4.0, 3.0)
n9 = occ9(px, py)
print(f"正对照: 西墙5x5={west} 隔断南段5x5={part} 空地5x5={floor} | "
      f"料堆3x3占据={n9}/9")
poses = re.findall(r'位姿\((-?\d+\.\d+),(-?\d+\.\d+),[-+]?\d',
                   open('/tmp/patrol2.log', encoding='utf-8').read())
near = [p for p in poses
        if (float(p[0]) - px) ** 2 + (float(p[1]) - py) ** 2 < 2.5 ** 2]
print(f"覆盖探针: patrol2 心跳 {len(poses)} 条，料堆2.5m内 {len(near)} 条")
if not (west >= 3 and part >= 3 and floor == 0 and len(near) > 0):
    print("PROBE_FAIL: 探针未自证")
elif n9 >= 5:
    print("ABSORB_SPAWN_PASS（mapping 模式吸收成功）")
else:
    print(f"ABSORB_SPAWN_FAIL: 料堆3x3占据={n9}/9")
PYEOF
echo "=== 8) 归档 ==="
cp /tmp/mapping_ctrl.log /tmp/scen_spawn.log /tmp/patrol1.log /tmp/patrol2.log \
   /tmp/slam_mapping.log "$OUT/" 2>/dev/null
cp /home/<user>/lab_mapping_ctrl.pgm /home/<user>/lab_mapping_ctrl.yaml "$OUT/" 2>/dev/null
VERDICT=$(grep -o "ABSORB_SPAWN_PASS\|ABSORB_SPAWN_FAIL\|PROBE_FAIL" \
    /tmp/mapping_ctrl.log | tail -1)
echo "VERDICT: ${VERDICT:-无}"
echo MAPPING_CTRL_DONE
