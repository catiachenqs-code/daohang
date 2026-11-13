#!/bin/bash
# 四臂停摆取证（2026-11-12 晨，只读）：晨会遗留问题——为何停在 run_6、run_5 去哪了
D=/mnt/d/导航
echo "== four_arm.log 尾 25 行（set -x 轨迹看卡在哪） =="
tail -25 /tmp/four_arm.log 2>/dev/null
echo
echo "== 各臂 run 目录 / 完成标记 / summary 概览 =="
for arm in none blind slow suppress; do
    dir="$D/experiments/four_arm/$arm"
    [ -d "$dir" ] || continue
    echo "--- $arm ---"
    for r in "$dir"/run_*; do
        [ -d "$r" ] || continue
        rn=$(basename "$r")
        done_mark=$(grep -c EVAL_RUN_DONE "$r/console.log" 2>/dev/null || echo 0)
        sum=$(ls -t "$r"/*.summary.yaml 2>/dev/null | head -1)
        if [ -n "$sum" ]; then
            sr=$(grep -A1 "^success_rate" "$sum" | tail -1 | tr -d " ")
            mt=$(stat -c %y "$sum" | cut -c6-19)
            echo "  $rn done=$done_mark SR行[$sr] $mt"
        else
            echo "  $rn done=$done_mark (无summary) $(stat -c %y "$r" | cut -c6-19)"
        fi
    done
done
echo
echo "== 最新 nav.log 尾 6 行（SR=0 现场证据） =="
tail -6 /tmp/nav.log 2>/dev/null
echo "== 夜批 state / 进程 =="
cat "$D/experiments/2026-11-11_夜批/state.txt" 2>/dev/null
pgrep -af "night_1111" | grep -v pgrep || echo "(无夜批进程)"
pgrep -cf "ign gazebo" || true
date "+%F %T"
