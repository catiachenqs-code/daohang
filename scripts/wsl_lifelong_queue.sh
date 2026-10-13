#!/bin/bash
# 排队执行器：等 n=8 批次跑完 → 自动跑 lifelong 冒烟。
# 日志：/tmp/lifelong_queue.log
exec > /tmp/lifelong_queue.log 2>&1
echo "[$(date +%H:%M:%S)] 等 n=8 批次跑完..."

# 最多等 3 小时（每 60 秒查一次）
for i in $(seq 1 180); do
    if grep -q "QUEUE_ALL_DONE" /mnt/d/导航/experiments/queue_state.txt 2>/dev/null; then
        echo "[$(date +%H:%M:%S)] n=8 批次完成，启动 lifelong 冒烟"
        bash /mnt/d/导航/scripts/wsl_lifelong_smoke.sh
        echo "[$(date +%H:%M:%S)] LIFELONG_QUEUE_DONE"
        exit 0
    fi
    sleep 60
done
echo "[$(date +%H:%M:%S)] 等待超时（3 小时），放弃"
exit 1
