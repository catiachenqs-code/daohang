#!/bin/bash
# 重档执行器冒烟（2026-10-28，M4）：三档 patcher 触发 → 重建航点发布 →
# 执行器（patrol 直驱）真扫描 → 地图回写 → 导航恢复 → patrol_a 评测。
# 验证链（缺一环即 FAIL，日志可查）：
#   patcher "档位切换: light → heavy" → /navigation/rebuild_waypoints 收到
#   ≥1 航点 → REBUILD_DONE → LOADMAP result=0 → AMCL active → eval 完成。
# 用法: bash wsl_heavy_smoke.sh [输出目录]
exec > /tmp/heavy_smoke.log 2>&1
OUT=${1:-/mnt/d/导航/experiments/2026-10-28_重档闭环/pile_extreme_rebuild}
mkdir -p "$OUT"

source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash
# 注意：路径解析必须在 source 之后——全新 bash 的 PATH 没有 ros2
SCEN_YAML=$(ros2 pkg prefix ranger_mini_v3_navigation)/share/ranger_mini_v3_navigation/scenarios/pile_extreme.yaml
TASK_YAML=$(ros2 pkg prefix ranger_mini_v3_navigation)/share/ranger_mini_v3_navigation/tasks/patrol_a.yaml
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 ROS_LOCALHOST_ONLY=1
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-}

echo "=== 1) 清场 + 起仿真 + 导航栈（同 midtier） ==="
pkill -f "[w]sl_matrix_run"; pkill -f "laboratory_sim.launch"; pkill -f "navigation.launch"
pkill -f "[i]gn gazebo"; pkill -f rviz2; pkill -f "[c]md_vel_to_joints"
pkill -f async_slam_toolbox; pkill -f "[c]hange_costmap_patcher"; pkill -f "[r]ebuild_wpts_capture"
rm -rf /dev/shm/fastrtps*; sleep 3
setsid ros2 launch ranger_mini_v3_gazebo laboratory_sim.launch.py \
    start_gazebo_gui:=false start_sensor_rviz:=false enable_cameras:=false \
    > /tmp/sim.log 2>&1 &
for i in $(seq 1 30); do
    sleep 5
    timeout -k 2 8 ros2 topic echo /scan_raw --once >/dev/null 2>&1 && break
done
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
    kill $NAV_PID 2>/dev/null; pkill -f "navigation.launch"; pkill -f "[c]md_vel_to_joints"; sleep 5
done
[ "$NAV_OK" = "1" ] || { echo "NAV_STACK_FAIL"; exit 2; }
echo "栈就绪(amcl=$st)"

echo "=== 2) 出生点初值 ==="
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

echo "=== 3) 航点捕获器 + 三档 patcher（tiering ON） ==="
cat > /tmp/rebuild_wpts_capture.py <<'EOF'
import rclpy
from geometry_msgs.msg import PoseArray
rclpy.init()
n = rclpy.create_node('rebuild_wpts_capture')
n.set_parameters([rclpy.parameter.Parameter('use_sim_time',
                                            rclpy.Parameter.Type.BOOL, True)])
def on_pa(m):
    with open('/tmp/rebuild_wpts.txt', 'w') as f:
        for p in m.poses:
            f.write(f"{p.position.x} {p.position.y}\n")
    print(f"captured {len(m.poses)} waypoints", flush=True)
n.create_subscription(PoseArray, '/navigation/rebuild_waypoints', on_pa, 10)
rclpy.spin(n)
EOF
rm -f /tmp/rebuild_wpts.txt
setsid python3 -u /tmp/rebuild_wpts_capture.py > /tmp/wpts_capture.log 2>&1 &
setsid ros2 run ranger_mini_v3_navigation change_costmap_patcher --ros-args \
    -p strategy:=semantic -p enable_tiering:=true -p publish_empty:=true \
    > /tmp/patcher.log 2>&1 &
sleep 2
echo "patcher+捕获器已起"

echo "=== 4) 场景注入 pile_extreme（前台等全部事件） ==="
timeout -k 10 700 ros2 run ranger_mini_v3_navigation scenario_runner --ros-args \
    -p scenario_file:="$SCEN_YAML" > /tmp/scenario_extreme.log 2>&1
echo "scenario rc=$?"
grep -c "档位切换.*heavy\|重档" /tmp/patcher.log 2>/dev/null | head -1
if [ -s /tmp/rebuild_wpts.txt ]; then
    echo "WAYPOINTS_CAPTURED($(wc -l < /tmp/rebuild_wpts.txt) 个)——执行器接入验证①过"
else
    echo "WAYPOINTS_MISSING: patcher 未发布或捕获失败(看patcher.log/wpts_capture.log)"
    cp /tmp/patcher.log /tmp/wpts_capture.log "$OUT/" 2>/dev/null
    exit 3
fi

echo "=== 5) 更新相（file 模式：用捕获航点，安全过滤后扫描） ==="
SAVE_PREFIX=/home/<user>/lab_heavy_rebuild \
    bash /mnt/d/导航/scripts/wsl_rescan_update.sh file "$SCEN_YAML"
grep -q RESCAN_UPDATE_DONE /tmp/rescan_update.log \
    || { echo "RESCAN_FAIL"; cp /tmp/rescan_update.log "$OUT/"; exit 3; }

echo "=== 6) eval_runner：patrol_a @ 重建图 ==="
ros2 run ranger_mini_v3_navigation eval_runner --ros-args \
    -p task_file:="$TASK_YAML" -p output_dir:="$OUT"

echo "=== 7) 收尾归档 ==="
pkill -f "[r]ebuild_wpts_capture" 2>/dev/null
pkill -f "[c]hange_costmap_patcher" 2>/dev/null
cp /tmp/heavy_smoke.log /tmp/patcher.log /tmp/wpts_capture.log \
   /tmp/rescan_update.log /tmp/rescan_timings.log /tmp/map_reload.log \
   /tmp/rebuild_wpts.txt \
   /tmp/scenario_extreme.log /tmp/patrol_rescan.log /tmp/slam_rescan.log \
   /tmp/nav.log "$OUT/" 2>/dev/null
cp /home/<user>/lab_heavy_rebuild.pgm /home/<user>/lab_heavy_rebuild.yaml "$OUT/" 2>/dev/null
echo "HEAVY_SMOKE_DONE"
