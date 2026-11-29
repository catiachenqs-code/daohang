#!/bin/bash
# Doorblock 四臂对照编排器（同一批次、同一栈、同一地图/参数）
#   用法: bash wsl_four_arm.sh [none blind suppress slow]
#   环境: N_RUNS=8 RUN_START=1
# 产物: experiments/four_arm/<arm>/run_N/{jsonl,summary,bag,logs,snapshots}
# 日志: /tmp/four_arm.log
#
# 四臂定义（与 wsl_eval_run.sh 的 ARM 对齐）：
#   none     无补丁（对照）
#   blind    盲补：所有 material_pile 事件都标
#   suppress 仅语义抑制：off_path/corridor 不标（旧 semantic）
#   slow     语义抑制 + corridor 降速（真 patch_slow）
#
# 关键：四臂都启动 cmd_vel_speed_limiter（pass-through=1.0），
# 只有 slow 臂在 corridor 事件后把它压到 0.5，保证控制链完全相同。
exec > /tmp/four_arm.log 2>&1
trap 'echo "[$(date +%H:%M:%S)] FOUR_ARM_EXIT signal=$? line=$BASH_LINENO cmd=$BASH_COMMAND" >> /tmp/four_arm.log' EXIT
set -x

D=/mnt/d/导航
EXP=${FOUR_ARM_EXP:-$D/experiments/four_arm}
TASK=$D/ranger_mini_v3_navigation/tasks/patrol_a.yaml
SCEN=$D/ranger_mini_v3_navigation/scenarios/pile_doorblock.yaml

source /opt/ros/humble/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
export ROS_LOCALHOST_ONLY=1
source ~/ranger_ws/install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-}
export GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
cd ~/ranger_ws

if ! ros2 pkg executables ranger_mini_v3_navigation 2>/dev/null | grep -q cmd_vel_speed_limiter; then
    echo "缺少新节点：先跑 bash $D/scripts/wsl_rebuild_nav.sh"
    exit 3
fi

start_stack() {
    pkill -f "laboratory_sim.launch" 2>/dev/null
    pkill -f "navigation.launch" 2>/dev/null
    pkill -f "ign gazebo" 2>/dev/null
    pkill -f rviz2 2>/dev/null
    pkill -f cmd_vel_to_joints 2>/dev/null
    pkill -f cmd_vel_speed_limiter 2>/dev/null
    pkill -f change_costmap_patcher 2>/dev/null
    pkill -9 -f scenario_runner 2>/dev/null
    pkill -9 -f eval_runner 2>/dev/null
    # WSL DDS 楔死：清 SHM 端口锁 + daemon 缓存（工程守则四）
    rm -rf /dev/shm/fastrtps* 2>/dev/null
    ros2 daemon stop >/dev/null 2>&1
    sleep 3
    for i in $(seq 1 15); do
        timeout -k 2 5 ros2 node list 2>/dev/null | grep -q "bt_navigator" || break
        sleep 2
    done

    setsid ros2 launch ranger_mini_v3_gazebo laboratory_sim.launch.py \
        start_gazebo_gui:=false start_sensor_rviz:=false enable_cameras:=false \
        > /tmp/sim.log 2>&1 &
    for i in $(seq 1 30); do
        sleep 5
        timeout -k 2 8 ros2 topic echo /scan_raw --once >/dev/null 2>&1 && break
    done

    # speed_limiter:=true 插入 pass-through 限幅节点（四臂一致）
    for try in 1 2 3; do
        setsid ros2 launch ranger_mini_v3_nav2 navigation.launch.py \
            rviz:=false speed_limiter:=true \
            > /tmp/nav.log 2>&1 &
        NAV_PID=$!
        st=""; bt=""; sent_init=""
        for i in $(seq 1 60); do
            sleep 2
            st=$(timeout -k 2 5 ros2 lifecycle get /amcl 2>/dev/null | head -1)
            bt=$(timeout -k 2 5 ros2 lifecycle get /bt_navigator 2>/dev/null | head -1)
            if [ -z "$sent_init" ]; then
                case "$st" in active*)
                    python3 - <<'PYEOF' >/dev/null 2>&1 && sent_init=1
import math, time, rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
rclpy.init()
n = rclpy.create_node('early_initpose')
n.set_parameters([rclpy.parameter.Parameter('use_sim_time',
                                            rclpy.Parameter.Type.BOOL, True)])
pub = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
m = PoseWithCovarianceStamped()
m.header.frame_id = 'map'
m.pose.pose.position.x, m.pose.pose.position.y = 2.3, 2.4
m.pose.pose.orientation.z = math.sin(math.pi / 4)
m.pose.pose.orientation.w = math.cos(math.pi / 4)
m.pose.covariance[0] = 0.05; m.pose.covariance[7] = 0.05; m.pose.covariance[35] = 0.03
end = time.time() + 3
while time.time() < end:
    m.header.stamp = n.get_clock().now().to_msg()
    pub.publish(m)
    rclpy.spin_once(n, timeout_sec=0.2)
rclpy.shutdown()
PYEOF
                    echo "[$(date +%H:%M:%S)] 已发出生点初值 (解锁 map->odom)";;
                esac
            fi
            case "$st:$bt" in
                active*:active*)
                    echo "[$(date +%H:%M:%S)] 栈就绪 (try$try amcl=$st bt=$bt)"
                    return 0;;
            esac
        done
        echo "[$(date +%H:%M:%S)] 导航未就绪 (try$try amcl='$st' bt='$bt')，重启"
        kill $NAV_PID 2>/dev/null
        pkill -f "navigation.launch" 2>/dev/null
        pkill -f cmd_vel_to_joints 2>/dev/null
        pkill -f cmd_vel_speed_limiter 2>/dev/null
        sleep 5
    done
    echo "[$(date +%H:%M:%S)] ⚠️ 栈三连败"; return 1
}

run_one() {  # $1=arm $2=run_no
    local arm=$1 rno=$2
    local out=$EXP/$arm/run_$rno
    if [ -f "$out/console.log" ] && grep -q "EVAL_RUN_DONE" "$out/console.log" 2>/dev/null; then
        echo "[$(date +%H:%M:%S)] $arm run_$rno 已有完整数据，跳过"
        return
    fi
    mkdir -p "$out"
    rm -f /tmp/patcher.log /tmp/eval_run.log
    echo "[$(date +%H:%M:%S)] ===== $arm run_$rno 开始 ====="
    start_stack || { echo "[$(date +%H:%M:%S)] $arm run_$rno SKIP（栈未就绪）"; return; }
    git -C "$D" rev-parse HEAD > "$out/code_commit.txt" 2>/dev/null
    git -C "$D" status --short > "$out/git_status.txt" 2>/dev/null

    setsid ros2 bag record -o "$out/bag" \
        /scan /odom /ground_truth/odom /amcl_pose /cmd_vel /cmd_vel_scaled \
        /navigation/change_event /navigation/change_event_gt \
        /navigation/speed_scale /clock /tf \
        > "$out/bag_recorder.log" 2>&1 &
    local BAG_PID=$!

    timeout -k 5 1500 bash $D/scripts/wsl_eval_run.sh "$TASK" "$out" "$SCEN" "$arm"
    local rc=$?
    kill -INT $BAG_PID 2>/dev/null; sleep 3
    kill -9 $BAG_PID 2>/dev/null
    pkill -f "ros2 bag record" 2>/dev/null

    cp /tmp/eval_run.log "$out/console.log" 2>/dev/null
    cp /tmp/nav.log "$out/nav.log" 2>/dev/null
    cp /tmp/sim.log "$out/sim.log" 2>/dev/null
    cp /tmp/patcher.log "$out/patcher.log" 2>/dev/null
    cp ~/ranger_ws/install/ranger_mini_v3_nav2/share/ranger_mini_v3_nav2/config/nav2_params.yaml \
        "$out/nav2_params.snapshot.yaml" 2>/dev/null
    cp ~/ranger_ws/install/ranger_mini_v3_nav2/share/ranger_mini_v3_nav2/maps/lab.yaml \
        "$out/map.snapshot.yaml" 2>/dev/null
    echo "[$(date +%H:%M:%S)] ===== $arm run_$rno 完成 (rc=$rc) ====="
}

ARMS=("$@")
[ ${#ARMS[@]} -eq 0 ] && ARMS=(none blind suppress slow)
N_RUNS="${N_RUNS:-8}"
RUN_START="${RUN_START:-1}"
for arm in "${ARMS[@]}"; do
    for r in $(seq "$RUN_START" "$N_RUNS"); do
        run_one "$arm" "$r"
    done
done

echo "FOUR_ARM_ALL_DONE"
