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

    ros2 launch ranger_mini_v3_gazebo laboratory_sim.launch.py \
        start_gazebo_gui:=false start_sensor_rviz:=false enable_cameras:=false \
        > /tmp/sim.log 2>&1 &
    for i in $(seq 1 30); do
        sleep 5
        timeout 8 ros2 topic echo /scan_raw --once >/dev/null 2>&1 && break
    done

    # 导航栈 + AMCL 激活自愈（≤3 次）
    for try in 1 2 3; do
        ros2 launch ranger_mini_v3_nav2 navigation.launch.py rviz:=false \
            > /tmp/nav.log 2>&1 &
        NAV_PID=$!
        st=""
        for i in $(seq 1 30); do
            sleep 2
            st=$(timeout 5 ros2 lifecycle get /amcl 2>/dev/null)
            case "$st" in *active*) echo "[$(date +%H:%M:%S)] 栈就绪 (nav try$try amcl=$st)"; return 0;; esac
        done
        echo "[$(date +%H:%M:%S)] 导航未就绪 (try$try amcl='$st')，重启"
        kill $NAV_PID 2>/dev/null
        pkill -f "navigation.launch" 2>/dev/null
        pkill -f cmd_vel_to_joints 2>/dev/null
        sleep 5
    done
    echo "[$(date +%H:%M:%S)] ⚠️ 栈三连败"; return 1
}

run_one() {  # $1=cond $2=run_no
    local cond=$1 rno=$2 scen=""
    # 已完整跑过的轮次跳过（console.log 有 EVAL_RUN_DONE 即算完整）
    if [ -f "$EXP/$cond/run_$rno/console.log" ] && \
       grep -q "EVAL_RUN_DONE" "$EXP/$cond/run_$rno/console.log" 2>/dev/null; then
        echo "[$(date +%H:%M:%S)] $cond run_$rno 已有完整数据，跳过"
        return
    fi
    [ "$cond" != "baseline" ] && scen="$D/ranger_mini_v3_navigation/scenarios/$cond.yaml"
    local out=$EXP/$cond/run_$rno
    mkdir -p "$out"
    echo "[$(date +%H:%M:%S)] ===== $cond run_$rno 开始 ====="
    start_stack || { echo "[$(date +%H:%M:%S)] $cond run_$rno SKIP（栈未就绪）"; return; }
    # rosbag：每轮都是配对数据集的采集机会（评审 P1-2，2026-10-10 补上）
    ros2 bag record -o "$out/bag" \
        /scan /odom /ground_truth/odom /amcl_pose /cmd_vel \
        /navigation/change_event /clock /tf \
        > "$out/bag_recorder.log" 2>&1 &
    local BAG_PID=$!
    # 评测（墙钟看门狗 25 分钟：RTF 异常低时防挂死，被杀则本轮数据残缺但流程继续）
    timeout 1500 bash $D/scripts/wsl_eval_run.sh "$TASK" "$out" "$scen"
    local rc=$?
    kill -INT $BAG_PID 2>/dev/null; sleep 3
    kill -9 $BAG_PID 2>/dev/null
    pkill -f "ros2 bag record" 2>/dev/null
    cp /tmp/eval_run.log "$out/console.log" 2>/dev/null
    cp /tmp/nav.log "$out/nav.log" 2>/dev/null
    cp /tmp/sim.log "$out/sim.log" 2>/dev/null
    echo "[$(date +%H:%M:%S)] ===== $cond run_$rno 完成 (rc=$rc) ====="
}

# 条件由参数给定；缺省跑全套（含 2026-10-10 新增的非挡路对照 pile_offpath）
CONDS=("$@")
[ ${#CONDS[@]} -eq 0 ] && CONDS=(baseline pile_offpath pile_light pile_heavy)
for cond in "${CONDS[@]}"; do
    for r in 1 2 3; do run_one "$cond" $r; done
done

echo "MATRIX_ALL_DONE"
