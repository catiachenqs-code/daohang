#!/bin/bash
# 区域重扫更新相（2026-10-28 新建，中/重档共用核心编舞）：
#   AMCL 暂停 → lifelong 加载干净底图 → patrol 扫描受影响区 → 存图 →
#   停 SLAM（TF 唯一发布权交还）→ load_map 热换图 → AMCL 恢复(当前真值初值)。
#
# 用法: wsl_rescan_update.sh <auto|file> <scenario_yaml>
#   auto  航点 = ChangeAssessor.region_waypoints(场景事件) - 安全过滤
#   file  航点 = /tmp/rebuild_wpts.txt（patcher /navigation/rebuild_waypoints
#               捕获产物，重档用）——安全过滤同样生效
# 环境变量:
#   BASE_GRAPH   干净底图 posegraph（默认 /home/<user>/lab_lifelong_base；
#                由冒烟脚本巡逻1后序列化并持久化到 maps_snapshot）
#   SAVE_PREFIX  存图前缀（默认 /home/<user>/lab_rescan）
# 产物: /tmp/rescan_timings.log（各步耗时，论文三档表"响应时间"数据源）
# 铁律: map→odom 全栈唯一发布者——AMCL 暂停与 SLAM 停止缺一步都会 TF 打架。
exec > /tmp/rescan_update.log 2>&1
MODE=$1; SCEN_YAML=$2
BASE_GRAPH=${BASE_GRAPH:-/home/<user>/lab_lifelong_base}
SAVE_PREFIX=${SAVE_PREFIX:-/home/<user>/lab_rescan}
PERSIST_DIR=/mnt/d/导航/maps_snapshot
RELOAD=/mnt/d/导航/scripts/wsl_map_reload.sh
SAFE_DIST=0.8   # 机器人半宽0.40+料堆半宽0.29=0.69，留 0.11 余量

source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 ROS_LOCALHOST_ONLY=1
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe

t() { date +%s; }
T0=$(t)
step() { echo "[$(date +%H:%M:%S)] $* ($(($(t)-LAST_T))s)"; LAST_T=$(t); }
LAST_T=$T0

echo "=== R0) 底图就位（$BASE_GRAPH） ==="
if [ ! -f "${BASE_GRAPH}.posegraph" ]; then
    if [ -f "$PERSIST_DIR/lab_lifelong_base.posegraph" ]; then
        cp "$PERSIST_DIR/lab_lifelong_base.posegraph" "$BASE_GRAPH.posegraph"
        echo "从 maps_snapshot 恢复底图"
    else
        echo "BASE_GRAPH_MISSING: 先跑冒烟（巡逻1后序列化）或 two_step 建底图"
        exit 3
    fi
fi

echo "=== R1) AMCL 暂停（让出 map→odom） ==="
bash "$RELOAD" amcl-pause
tail -2 /tmp/map_reload.log
step "amcl-pause"

echo "=== R2) 配置 lifelong 加载底图并启动 ==="
LIFELONG_YAML=~/ranger_ws/install/ranger_mini_v3_nav2/share/ranger_mini_v3_nav2/config/slam_toolbox_lifelong.yaml
sed -i "s|    # map_file_name: /home/<user>/lab_lifelong|    map_file_name: $BASE_GRAPH|" "$LIFELONG_YAML"
sed -i 's|    # map_start_pose|    map_start_pose|' "$LIFELONG_YAML"
sed -i 's|    # map_start_at_dock|    map_start_at_dock|' "$LIFELONG_YAML"
grep -q "^ *map_file_name:" "$LIFELONG_YAML" || { echo "LIFELONG_YAML_SED_FAIL"; exit 3; }
setsid ros2 launch ranger_mini_v3_nav2 slam_lifelong.launch.py rviz:=false \
    > /tmp/slam_rescan.log 2>&1 &
SLAM_OK=0
for i in $(seq 1 20); do
    sleep 3
    timeout -k 2 8 ros2 topic list 2>/dev/null | grep -qx "/map" && { SLAM_OK=1; break; }
done
[ "$SLAM_OK" = "1" ] && echo "SLAM_UP" || { echo "SLAM_UP_FAIL"; exit 3; }
step "slam_lifelong 启动"

echo "=== R3) 扫描航点（mode=$MODE） ==="
SCEN_YAML="$SCEN_YAML" MODE="$MODE" SAFE_DIST="$SAFE_DIST" python3 - <<'PYEOF' > /tmp/rescan_wpts.txt
import os
import sys
import yaml

sys.path.insert(0, '/home/<user>/ranger_ws/install/ranger_mini_v3_navigation/'
               'lib/python3.10/site-packages')
from ranger_mini_v3_navigation.change_assessor import ChangeAssessor

mode = os.environ['MODE']
safe = float(os.environ['SAFE_DIST'])
scen = os.environ['SCEN_YAML']
events = yaml.safe_load(open(scen))['events']
poses = [(e['pose'][0], e['pose'][1]) for e in events
         if e['action'] in ('spawn', 'move') and e.get('tag') == 'material_pile']

if mode == 'file':
    pts = []
    for line in open('/tmp/rebuild_wpts.txt'):
        x, y = line.split()
        pts.append((float(x), float(y)))
else:
    a = ChangeAssessor()
    for e in events:
        if e['action'] in ('spawn', 'move'):
            a.add_event({'action': e['action'], 'name': e['name'],
                         'pose': e['pose']})
    pts = a.region_waypoints()

kept = [p for p in pts
        if all((p[0]-ex)**2 + (p[1]-ey)**2 >= safe**2 for ex, ey in poses)]
if not kept:   # 聚簇太密网格全被滤掉 → 四向 1.5m 观察点兜底
    cx = sum(p[0] for p in poses)/len(poses)
    cy = sum(p[1] for p in poses)/len(poses)
    kept = [(cx+1.5, cy), (cx, cy+1.5), (cx-1.5, cy), (cx, cy-1.5)]
print(';'.join(f'{x:.2f},{y:.2f}' for x, y in kept))
print(f'# 原始{len(pts)} 滤后{len(kept)}（事件{len(poses)}个，安全距{safe}m）',
      file=sys.stderr)
PYEOF
WPTS=$(head -1 /tmp/rescan_wpts.txt)
echo "扫描航点: $WPTS"
step "航点计算(滤后 $(echo $WPTS | tr ';' '\n' | wc -l) 个)"

echo "=== R4) patrol 扫描（吸收变化进底图） ==="
cp /mnt/d/导航/scripts/patrol.py ~/patrol.py
setsid python3 -u ~/patrol.py --waypoints "$WPTS" > /tmp/patrol_rescan.log 2>&1 &
P_PID=$!
for i in $(seq 1 240); do
    grep -q "REBUILD_DONE" /tmp/patrol_rescan.log 2>/dev/null && break
    sleep 5
done
kill -9 $P_PID 2>/dev/null
grep -q "REBUILD_DONE" /tmp/patrol_rescan.log \
    && echo "SCAN_DONE" || echo "SCAN_TIMEOUT(看patrol_rescan.log)"
step "区域扫描"

echo "=== R5) 存图 + 停 SLAM ==="
bash "$RELOAD" save "$SAVE_PREFIX" | tail -1
tail -1 /tmp/map_reload.log
pkill -f async_slam_toolbox; sleep 3
echo "SLAM 已停（map→odom 交还 AMCL）"
step "存图+停SLAM"

echo "=== R6) 热换图 + AMCL 恢复 ==="
bash "$RELOAD" hot-load "$SAVE_PREFIX" | tail -2
tail -2 /tmp/map_reload.log
bash "$RELOAD" amcl-resume-gt | tail -2
tail -2 /tmp/map_reload.log
sleep 8   # AMCL 收敛
bash "$RELOAD" amcl-state
step "热换图+恢复"

TOTAL=$((($(t)-T0)))
echo "RESCAN_TOTAL_WALL_S=$TOTAL" | tee /tmp/rescan_timings.log
echo "RESCAN_UPDATE_DONE"
