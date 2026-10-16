#!/bin/bash
# Motivation 矩阵编排器（一个隐藏窗口跑完全部，日志 /tmp/matrix.log）：
#   用法: bash wsl_matrix_run.sh <cond> [<cond> ...]
#   cond ∈ baseline | pile_offpath | pile_light | pile_heavy，每个条件 ×3 轮
# 每轮：清场 → 冷启动仿真+导航(AMCL 自愈) → rosbag 录制 → wsl_eval_run.sh
# 产物：D:\导航\experiments\<cond>\run_N\{jsonl,summary.yaml,console.log,nav.log,bag/}
exec > /tmp/matrix.log 2>&1
# 死亡取证：编排器异常退出时记录信号 + 执行轨迹（两次神秘死亡都在第 2/3 轮 start_stack 段）
trap 'echo "[$(date +%H:%M:%S)] MATRIX_EXIT signal=$? line=$BASH_LINENO cmd=$BASH_COMMAND" >> /tmp/matrix.log' EXIT
set -x

D=/mnt/d/导航
EXP=$D/experiments
TASK=$D/ranger_mini_v3_navigation/tasks/patrol_a.yaml

source /opt/ros/humble/setup.bash
# WSL2 的 /dev/shm + FastDDS SHM 传输会留僵尸端口锁（幽灵服务/秒拒根因之一）→ 纯 UDP
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
# WSL2 vEthernet 上 FastDDS 服务响应会丢包（lifecycle 卡死根因）→ 强制 loopback
export ROS_LOCALHOST_ONLY=1
source ~/ranger_ws/install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-}
export GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
cd ~/ranger_ws

start_stack() {
    pkill -f "laboratory_sim.launch" 2>/dev/null
    pkill -f "navigation.launch" 2>/dev/null
    pkill -f "ign gazebo" 2>/dev/null
    pkill -f rviz2 2>/dev/null
    pkill -f cmd_vel_to_joints 2>/dev/null
    pkill -f async_slam_toolbox 2>/dev/null
    pkill -9 -f scenario_runner 2>/dev/null
    pkill -9 -f eval_runner 2>/dev/null
    sleep 3
    # 等 DDS 里的旧 bt_navigator 真正消散（否则动作服务探测会匹配到幽灵，
    # 新目标全被秒拒——run_3 四连 goal_reject 的根因，2026-10-10）
    for i in $(seq 1 15); do
        timeout -k 2 5 ros2 node list 2>/dev/null | grep -q "bt_navigator" || break
        sleep 2
    done

    # setsid：隔离进程组——ros2 launch 被 pkill 后清场会杀整个进程组，
    # 不隔离就会连坐杀死矩阵编排器本身（2026-10-10 三次神秘死亡的根因）
    setsid ros2 launch ranger_mini_v3_gazebo laboratory_sim.launch.py \
        start_gazebo_gui:=false start_sensor_rviz:=false enable_cameras:=false \
        > /tmp/sim.log 2>&1 &
    for i in $(seq 1 30); do
        sleep 5
        timeout -k 2 8 ros2 topic echo /scan_raw --once >/dev/null 2>&1 && break
    done

    # 导航栈 + 激活自愈（≤3 次）：AMCL 和 bt_navigator 都必须 active——
    # bt_navigator 停在 inactive 时动作服务存在但收目标秒拒（2026-10-10 实证）
    for try in 1 2 3; do
        setsid ros2 launch ranger_mini_v3_nav2 navigation.launch.py rviz:=false \
            > /tmp/nav.log 2>&1 &
        NAV_PID=$!
        st=""; bt=""; sent_init=""
        for i in $(seq 1 60); do
            sleep 2
            st=$(timeout -k 2 5 ros2 lifecycle get /amcl 2>/dev/null | head -1)
            bt=$(timeout -k 2 5 ros2 lifecycle get /bt_navigator 2>/dev/null | head -1)
            # Humble AMCL 收到 /initialpose 前不发 map->odom（日志实证），
            # planner 激活会永等。机器人刚随新仿真出生在 (2.3,2.4,π/2)——
            # AMCL 一激活就发固定初值解锁 TF，评测脚本稍后会用真值再精发一次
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
            # 前缀匹配：inactive 里含 active 子串，*active* 会误放行
            case "$st:$bt" in
                active*:active*)
                    echo "[$(date +%H:%M:%S)] 栈就绪 (nav try$try amcl=$st bt=$bt)"
                    return 0;;
            esac
        done
        echo "[$(date +%H:%M:%S)] 导航未就绪 (try$try amcl='$st' bt='$bt')，重启"
        kill $NAV_PID 2>/dev/null
        pkill -f "navigation.launch" 2>/dev/null
        pkill -f cmd_vel_to_joints 2>/dev/null
        sleep 5
    done
    echo "[$(date +%H:%M:%S)] ⚠️ 栈三连败"; return 1
}

run_one() {  # $1=cond $2=run_no
    local cond=$1 rno=$2 scen=""
    local suffix=""; [ "${PATCHER:-0}" = "1" ] && suffix="_on"
    local out=$EXP/${cond}${suffix}/run_$rno
    # 守卫查带后缀目录，否则补丁组被对照组数据误跳（2026-10-13 两次翻车）
    if [ -f "$out/console.log" ] &&        grep -q "EVAL_RUN_DONE" "$out/console.log" 2>/dev/null; then
        echo "[$(date +%H:%M:%S)] ${cond}${suffix} run_$rno 已有完整数据，跳过"
        return
    fi
    [ "$cond" != "baseline" ] && scen="$D/ranger_mini_v3_navigation/scenarios/$cond.yaml"
    mkdir -p "$out"
    echo "[$(date +%H:%M:%S)] ===== ${cond}${suffix} run_$rno 开始 ====="
    start_stack || { echo "[$(date +%H:%M:%S)] ${cond}${suffix} run_$rno SKIP（栈未就绪）"; return; }
    setsid ros2 bag record -o "$out/bag"         /scan /odom /ground_truth/odom /amcl_pose /cmd_vel         /navigation/change_event /clock /tf         > "$out/bag_recorder.log" 2>&1 &
    local BAG_PID=$!
    local PATCHER_ARG=""; [ "${PATCHER:-0}" = "1" ] && PATCHER_ARG="patcher"
    timeout 1500 bash $D/scripts/wsl_eval_run.sh "$TASK" "$out" "$scen" "$PATCHER_ARG"
    local rc=$?
    kill -INT $BAG_PID 2>/dev/null; sleep 3
    kill -9 $BAG_PID 2>/dev/null
    pkill -f "ros2 bag record" 2>/dev/null
    cp /tmp/eval_run.log "$out/console.log" 2>/dev/null
    cp /tmp/nav.log "$out/nav.log" 2>/dev/null
    cp /tmp/sim.log "$out/sim.log" 2>/dev/null
    cp ~/ranger_ws/install/ranger_mini_v3_nav2/share/ranger_mini_v3_nav2/config/nav2_params.yaml        "$out/nav2_params.snapshot.yaml" 2>/dev/null
    cp ~/ranger_ws/install/ranger_mini_v3_nav2/share/ranger_mini_v3_nav2/maps/lab.yaml        "$out/map.snapshot.yaml" 2>/dev/null
    echo "[$(date +%H:%M:%S)] ===== ${cond}${suffix} run_$rno 完成 (rc=$rc) ====="
}

# 条件由参数给定；缺省跑全套（含 2026-10-10 新增的非挡路对照 pile_offpath）
CONDS=("$@")
[ ${#CONDS[@]} -eq 0 ] && CONDS=(baseline pile_offpath pile_light pile_heavy)
N_RUNS="${N_RUNS:-5}"   # n=5 补跑：N_RUNS=5 bash wsl_matrix_run.sh ...
for cond in "${CONDS[@]}"; do
    for r in $(seq 1 $N_RUNS); do run_one "$cond" $r; done
done

echo "MATRIX_ALL_DONE"
