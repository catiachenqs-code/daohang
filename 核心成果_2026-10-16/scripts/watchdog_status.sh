#!/bin/bash
# 看门狗状态探针（工程守则四.1：复杂命令走脚本；内联命令经 Git Bash→wsl 中继会被双重展开搅碎，
# 2026-10-13 学费：$d 被外层 shell 展开为空，三个 pile 全报 ": 0" 假阴性）
# 用法（Windows 侧）：MSYS_NO_PATHCONV=1 wsl -d Ubuntu-22.04 -- bash /mnt/d/导航/scripts/watchdog_status.sh
E=/mnt/d/导航/experiments
echo "=== $(date '+%F %T') 看门狗状态探针 ==="

pids=$(pgrep -f "[w]sl_matrix_run" || true)
if [ -n "$pids" ]; then
    echo "矩阵进程: UP"
    ps -o pid,ppid,etime,args -p "$(echo $pids | tr '\n' ',' | sed 's/,$//')" 2>/dev/null
else
    echo "矩阵进程: DOWN"
fi

echo "--- queue_state.txt 尾部 ---"
tail -n 3 "$E/queue_state.txt" 2>/dev/null || echo "(不存在)"

echo "--- 各 pile 数据量（正对照：run 目录数 vs summary 文件数 + 最新 mtime）---"
for d in pile_light_on pile_heavy_on pile_doorblock_on; do
    runs=$(ls -d "$E/$d"/run_* 2>/dev/null | wc -l)
    sums=$(find "$E/$d" -maxdepth 2 -name '*summary*' 2>/dev/null | wc -l)
    last=$(ls -dt "$E/$d"/run_* 2>/dev/null | head -1)
    if [ -n "$last" ]; then
        mt=$(stat -c '%y' "$last" 2>/dev/null | cut -d. -f1)
    else
        mt='-'
    fi
    echo "$d: run目录=$runs summary=$sums 最新run修改=$mt"
done

echo "--- /tmp/queue.log 尾部 ---"
tail -n 6 /tmp/queue.log 2>/dev/null || echo "(无)"
