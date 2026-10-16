#!/bin/bash
# 批次队列执行器（45 小时计划的发动机，由看门狗 cron 反复拉起）：
#   逐行消费 /mnt/d/导航/experiments/queue.txt，每行一批（可带 N=10 前缀定轮数），
#   调 wsl_matrix_run.sh（可重入：完成的 run 自动跳过）。全部完成后写 QUEUE_ALL_DONE。
# 防双开：flock + 检查矩阵是否在跑。降低白天抢占：nice -n 10。
exec >> /tmp/queue.log 2>&1
Q=/mnt/d/导航/experiments/queue.txt
STATE=/mnt/d/导航/experiments/queue_state.txt

exec 9>/tmp/queue.lock
flock -n 9 || { echo "[$(date +%m-%d_%H:%M)] 队列已在运行，退出"; exit 0; }
[ -f "$Q" ] || { echo "[$(date +%m-%d_%H:%M)] 无 queue.txt"; exit 1; }
# 矩阵本体在跑就别开新批次（cron 下次再来看）
pgrep -f "wsl_matrix_run" >/dev/null && { echo "[$(date +%m-%d_%H:%M)] 矩阵在跑，退出"; exit 0; }

grep -q "QUEUE_ALL_DONE" "$STATE" 2>/dev/null && { echo "队列早已完成"; exit 0; }
touch "$STATE"

total=$(grep -c . "$Q"); i=0
while IFS= read -r line; do
    [ -z "$line" ] && continue
    i=$((i+1))
    grep -qx "done:$i" "$STATE" && continue
    n=""; export PATCHER=0
    case "$line" in
        PATCHER=1*) export PATCHER=1; line="${line#PATCHER=1 }";;
        PATCHER=0*) export PATCHER=0; line="${line#PATCHER=0 }";;
    esac
    case "$line" in
        N=*) n="${line%% *}"; line="${line#* }";;
    esac
    echo "[$(date +%m-%d_%H:%M)] 批次 $i/$total: $line ($n)"
    if [ -n "$n" ]; then
        export N_RUNS="${n#N=}"
    else
        unset N_RUNS
    fi
    nice -n 10 bash /mnt/d/导航/scripts/wsl_matrix_run.sh $line 9>&-
    echo "done:$i" >> "$STATE"
done < "$Q"
echo "QUEUE_ALL_DONE $(date +%m-%d_%H:%M)" >> "$STATE"
echo "[$(date +%m-%d_%H:%M)] 全部批次完成"
