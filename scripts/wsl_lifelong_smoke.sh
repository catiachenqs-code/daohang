#!/bin/bash
# W2 中档冒烟（2026-10-28 重写）：lifelong 续建"变化吸收"双向验证。
# 链路：仿真+cmd_vel_to_joints → lifelong 从零建图 → 巡逻1 → scenario_runner
#   真实 spawn 竖放料堆 → 巡逻2 → 断言料堆格转占据（出现→上图，判死项）
#   → 真实 delete → 巡逻3 → 记录料堆格消图情况（消失→消图，只记录不判死）。
#
# 2026-10-14 三轮失败的归因修正（本次重写的动机，均非"环境劣化"）：
#   ① 旧脚本 pkill 了 cmd_vel_to_joints 却从不启动它 → /cmd_vel 没人执行 →
#      机器人不动 → 图 87% 未知（与 10-15 定案的 mapping 误诊同根因，
#      当时修复清单漏了本脚本）；
#   ② 旧"注入"只往 /navigation/change_event 发一条消息，Gazebo 里从没有
#      真料堆 —— 激光看不到新障碍，断言物理上不可能通过；
#   ③ 第 2/3 轮 /ground_truth/odom 数据面断流（WSL 楔死病）→ patrol.py v3
#      已加 /odom 兜底（仿真里两话题恒等）。
# 断言纪律（工程守则第零节）：探针先自证——墙格=占据、空地格=自由、
# 巡逻确实到过料堆附近，三者全过才判"吸收失败"，否则先判"测量问题"。
exec > /tmp/lifelong_smoke.log 2>&1
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 ROS_LOCALHOST_ONLY=1
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-}

ARCHIVE=/mnt/d/导航/experiments/2026-10-28_中档冒烟闭环
mkdir -p "$ARCHIVE"
PILE_X=5.9; PILE_Y=2.4

echo "=== 1) 清场 ==="
pkill -f "[w]sl_matrix_run"; pkill -f "[w]sl_batch_queue"
pkill -f "laboratory_sim.launch"; pkill -f "navigation.launch"
pkill -f "[i]gn gazebo"; pkill -f rviz2; pkill -f "[c]md_vel_to_joints"
pkill -f async_slam_toolbox; pkill -f "[c]hange_costmap_patcher"
rm -rf /dev/shm/fastrtps*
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

# 旧版第 1 轮失败的根因行：/cmd_vel 必须有人执行，否则机器人永不动
setsid ros2 run ranger_mini_v3_gazebo cmd_vel_to_joints.py > /tmp/cmdvel.log 2>&1 &
sleep 3
if pgrep -cf "[c]md_vel_to_joints" >/dev/null; then echo "CMDVEL_UP"; else echo "CMDVEL_MISSING(致命)"; fi

echo "=== 3) 起 lifelong 建图（从零，不加载底图，保持冒烟自包含） ==="
setsid ros2 launch ranger_mini_v3_nav2 slam_lifelong.launch.py rviz:=false \
    > /tmp/lifelong.log 2>&1 &
sleep 10
timeout -k 2 8 ros2 topic list 2>/dev/null | grep -qx "/map" && echo "LIFELONG_UP"

run_patrol() {  # $1=日志名；PATROL_DONE 或 200×5s 超时后收杀
    # 自愈守卫：2026-10-28 排练轮里 cmd_vel_to_joints 曾无声死亡（巡逻3 冻结
    # 在 ROTATION_STUCK，日志无报错、无 OOM）——死因未定，先守卫+重启+留痕
    if ! pgrep -f "[c]md_vel_to_joints" >/dev/null; then
        echo "[自愈] cmd_vel_to_joints 不在，重启"
        setsid ros2 run ranger_mini_v3_gazebo cmd_vel_to_joints.py > /tmp/cmdvel.log 2>&1 &
        sleep 3
        pgrep -cf "[c]md_vel_to_joints" >/dev/null && echo "[自愈] 重启成功" \
            || echo "[自愈] 重启失败(致命)"
    fi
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

echo "=== 4) 巡逻1：建底图 ==="
run_patrol patrol1.log

echo "=== 4.5) 序列化干净底图（中/重档更新相复用，持久化到 maps_snapshot） ==="
python3 - <<'PYEOF'
import time, rclpy
from slam_toolbox.srv import SerializePoseGraph
rclpy.init()
n = rclpy.create_node('smoke_serializer')
cli = n.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
req = SerializePoseGraph.Request()
req.filename = '/home/<user>/lab_lifelong_base'
req.format = 'DATA'
if not cli.wait_for_service(timeout_sec=10):
    print('SERIALIZE_SERVICE_NOT_FOUND')
else:
    fut = cli.call_async(req)
    t0 = time.monotonic()
    while not fut.done() and time.monotonic() - t0 < 15:
        rclpy.spin_once(n, timeout_sec=0.2)
    print(f'SERIALIZED: {fut.result()}' if fut.done() else 'SERIALIZE_TIMEOUT')
rclpy.shutdown()
PYEOF
mkdir -p /mnt/d/导航/maps_snapshot
cp /home/<user>/lab_lifelong_base.posegraph /mnt/d/导航/maps_snapshot/ 2>/dev/null \
    && echo "底图已持久化 maps_snapshot/lab_lifelong_base.posegraph" \
    || echo "底图序列化失败（中/重档更新相将退回 two_step 建图）"

echo "=== 5) 真实注入料堆（scenario_runner，Gazebo 实体级） ==="
SCEN_DIR=$(ros2 pkg prefix ranger_mini_v3_navigation)/share/ranger_mini_v3_navigation/scenarios
# 教训（排练轮）：-p 不带 --ros-args 会被 rcl 当 remap 规则吞掉，参数进不去
timeout -k 5 150 ros2 run ranger_mini_v3_navigation scenario_runner --ros-args \
    -p scenario_file:=$SCEN_DIR/pile_lifelong_scan.yaml > /tmp/scen_spawn.log 2>&1
if grep -q "pile_scan_1" /tmp/scen_spawn.log 2>/dev/null; then
    echo "SPAWN_RUNNER_DONE"
else
    echo "SPAWN_RUNNER_LOG_UNCLEAR(看scen_spawn.log，地图断言仍是最终裁判)"
fi

echo "=== 6) 巡逻2：吸收变化 ==="
run_patrol patrol2.log

echo "=== 7) 存图 + 出现方向断言（判死项） ==="
ros2 run nav2_map_server map_saver_cli -f /home/<user>/lab_lifelong_spawn 2>&1 | tail -1
PILE_X=$PILE_X PILE_Y=$PILE_Y python3 - <<'PYEOF'
# 读图探针自校准：墙格应占据、空地格应自由、patrol2 应到过料堆 2.5m 内。
# PGM 值约定（nav2 map_saver）：0=占据 254=自由 205=未知。
import os, re, yaml
from collections import Counter
px, py = float(os.environ['PILE_X']), float(os.environ['PILE_Y'])
m = yaml.safe_load(open('/home/<user>/lab_lifelong_spawn.yaml'))
ox, oy, res = m['origin'][0], m['origin'][1], m['resolution']
with open('/home/<user>/lab_lifelong_spawn.pgm', 'rb') as f:
    line = f.readline()  # P5
    line = f.readline()
    while line.startswith(b'#'):
        line = f.readline()
    w, h = (int(v) for v in line.split())
    f.readline()
    data = f.read()
cnt = Counter(data)
print(f"图幅{w}x{h} occ={sum(v for k, v in cnt.items() if k < 100)} "
      f"free={cnt.get(254, 0)} unk={cnt.get(205, 0)}")
def cc(x, y):
    cx, cy = int((x - ox) / res), int((y - oy) / res)
    return data[cy * w + cx] if 0 <= cx < w and 0 <= cy < h else None
def occ9(x, y):  # 3x3 邻域占据格数（抗单格抖动）
    cx, cy = int((x - ox) / res), int((y - oy) / res)
    return sum(1 for dx in (-1, 0, 1) for dy in (-1, 0, 1)
               if 0 <= cx + dx < w and 0 <= cy + dy < h
               and data[(cy + dy) * w + cx + dx] < 100)
def n5(x, y):  # 5x5 邻域占据格数（正对照用——墙只有 1~2 格厚，单点必差格，
               # 排练轮实测：西墙 5/25、隔断南段 11/25、空地 0/25）
    cx, cy = int((x - ox) / res), int((y - oy) / res)
    return sum(1 for dx in (-2, -1, 0, 1, 2) for dy in (-2, -1, 0, 1, 2)
               if 0 <= cx + dx < w and 0 <= cy + dy < h
               and data[(cy + dy) * w + cx + dx] < 100)
west, part, floor = n5(1.3, 3.0), n5(5.7, 2.1), n5(4.0, 3.0)
n9 = occ9(px, py)
print(f"正对照: 西墙(1.3,3.0)5x5={west} 隔断南段(5.7,2.1)5x5={part} "
      f"空地(4.0,3.0)5x5={floor} | 料堆({px},{py}) 3x3占据={n9}/9")
poses = re.findall(r'位姿\((-?\d+\.\d+),(-?\d+\.\d+),[-+]?\d',
                   open('/tmp/patrol2.log', encoding='utf-8').read())
near = [p for p in poses
        if (float(p[0]) - px) ** 2 + (float(p[1]) - py) ** 2 < 2.5 ** 2]
print(f"覆盖探针: patrol2 心跳 {len(poses)} 条，料堆2.5m内 {len(near)} 条")
ok_probe = west >= 3 and part >= 3 and floor == 0
ok_cover = len(near) > 0
ok_pile = n9 >= 5
if not (ok_probe and ok_cover):
    print(f"PROBE_FAIL: 探针未自证(西墙={west} 隔断={part} 空地={floor} "
          f"cover={len(near)}) —— 按守则第零节，先怀疑测量再怀疑吸收")
elif ok_pile:
    print("ABSORB_SPAWN_PASS（出现→上图）")
else:
    print(f"ABSORB_SPAWN_FAIL: 料堆3x3占据={n9}/9（探针与覆盖均正常，判定吸收失败）")
PYEOF

echo "=== 8) 真实删除料堆 ==="
timeout -k 5 150 ros2 run ranger_mini_v3_navigation scenario_runner --ros-args \
    -p scenario_file:=$SCEN_DIR/pile_lifelong_scan_del.yaml > /tmp/scen_del.log 2>&1
echo "删除指令已发"

echo "=== 9) 巡逻3 + 消失方向记录（只记录不判死） ==="
run_patrol patrol3.log
ros2 run nav2_map_server map_saver_cli -f /home/<user>/lab_lifelong_del 2>&1 | tail -1
PILE_X=$PILE_X PILE_Y=$PILE_Y python3 - <<'PYEOF'
import os, yaml
px, py = float(os.environ['PILE_X']), float(os.environ['PILE_Y'])
m = yaml.safe_load(open('/home/<user>/lab_lifelong_del.yaml'))
ox, oy, res = m['origin'][0], m['origin'][1], m['resolution']
with open('/home/<user>/lab_lifelong_del.pgm', 'rb') as f:
    line = f.readline(); line = f.readline()
    while line.startswith(b'#'):
        line = f.readline()
    w, h = (int(v) for v in line.split()); f.readline(); data = f.read()
def occ9(x, y):
    cx, cy = int((x - ox) / res), int((y - oy) / res)
    return sum(1 for dx in (-1, 0, 1) for dy in (-1, 0, 1)
               if 0 <= cx + dx < w and 0 <= cy + dy < h
               and data[(cy + dy) * w + cx + dx] < 100)
n9 = occ9(px, py)
if n9 >= 5:
    print("MAP_DELETE_RESULT: 占据残影（lifelong 未擦除已消失障碍）")
elif n9 == 0:
    print("MAP_DELETE_RESULT: 已消图（该格回到自由/未知）")
else:
    print(f"MAP_DELETE_RESULT: 部分残影（3x3占据={n9}/9）")
PYEOF

echo "=== 10) 归档（防 wsl --shutdown 丢 /tmp） ==="
cp /tmp/lifelong_smoke.log /tmp/sim.log /tmp/cmdvel.log /tmp/lifelong.log \
   /tmp/patrol1.log /tmp/patrol2.log /tmp/patrol3.log \
   /tmp/scen_spawn.log /tmp/scen_del.log "$ARCHIVE/" 2>/dev/null
cp /home/<user>/lab_lifelong_spawn.pgm /home/<user>/lab_lifelong_spawn.yaml \
   /home/<user>/lab_lifelong_del.pgm /home/<user>/lab_lifelong_del.yaml \
   "$ARCHIVE/" 2>/dev/null

VERDICT=$(grep -o "ABSORB_SPAWN_PASS\|ABSORB_SPAWN_FAIL\|PROBE_FAIL" \
    /tmp/lifelong_smoke.log | tail -1)
echo "VERDICT: ${VERDICT:-无断言输出}"
[ "$VERDICT" = "ABSORB_SPAWN_PASS" ] && echo LIFELONG_SMOKE_PASS
echo LIFELONG_SMOKE_DONE
