#!/bin/bash
# 夜批 v2 状态探针（2026-11-13 起，看门狗专用）：
# 守则四——复杂命令一律走脚本文件（内联 wsl 命令的 $ 与引号会被中继吃掉）。
D=/mnt/d/导航
echo "== 夜批v2进程 =="
pgrep -af "night2_1112" | grep -v pgrep || echo "(无)"
echo "== four_arm 各臂完成轮（console.log 含 EVAL_RUN_DONE） =="
for arm in none blind slow suppress; do
    n=0
    for c in "$D/experiments/four_arm/$arm"/run_*/console.log; do
        [ -f "$c" ] && grep -q EVAL_RUN_DONE "$c" && n=$((n+1))
    done
    echo "  $arm: $n/8"
done
echo "== 最新 four_arm summary mtime =="
ls -t "$D/experiments/four_arm"/*/run_*/*.summary.yaml 2>/dev/null | head -1 | xargs -r stat -c "%y" 2>/dev/null | cut -c1-19
echo "== state2.txt =="
cat "$D/experiments/2026-11-11_夜批/state2.txt" 2>/dev/null || echo "(空)"
echo "== night2 log 尾 3 行与 mtime =="
tail -3 /tmp/night2_1112.log 2>/dev/null
stat -c "night2_1112.log mtime: %y" /tmp/night2_1112.log 2>/dev/null | cut -c1-30
echo "== 工作进程粗探 =="
pgrep -cf "gazebo" || true
pgrep -cf "patrol.py" || true
echo "== 旧夜批 state（历史） =="
tail -2 "$D/experiments/2026-11-11_夜批/state.txt" 2>/dev/null
echo "== 当前时间 =="
date "+%F %T"
