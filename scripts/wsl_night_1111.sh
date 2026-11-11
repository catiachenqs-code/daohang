#!/bin/bash
# 2026-11-11 夜批总编排（可重入，flock 防双开，5 分钟心跳供看门狗判活）：
#   M1 中档冒烟正式轮 → M2 回写管道验证 → M3 stale/fresh 两臂 → M4 重档执行器
#   → 四臂补跑（skip-guard 复用已有 5 轮，补 27 轮）。
# 持久状态：experiments/2026-11-11_夜批/state.txt（每阶段完成打标，重入跳过）。
# 铁律继承：所有阶段脚本自带清场；阶段子进程关 FD9 防锁继承（工程守则七点五）。
exec > /tmp/night_1111.log 2>&1
D=/mnt/d/导航
STATE=$D/experiments/2026-11-11_夜批/state.txt
mkdir -p "$D/experiments/2026-11-11_夜批"
touch "$STATE"

exec 9>/tmp/night_1111.lock
flock -n 9 || { echo "夜批已在运行，本次退出"; exit 0; }

mark() { echo "$1 $(date '+%m-%d %H:%M:%S')" >> "$STATE"; }
have() { grep -q "^$1" "$STATE" 2>/dev/null; }

# 心跳：看门狗以本日志 mtime 判楔死（阈值 30 分钟），阶段间隙也不许哑火
( while true; do
    echo "[hb] $(date '+%H:%M:%S') last=$(tail -1 "$STATE" 2>/dev/null)"
    sleep 300
  done ) >> /tmp/night_1111.log 9>&- &

echo "=== 夜批启动 $(date) 已完成标记: $(grep -c . "$STATE") ==="

if ! have M1_DONE; then
    echo "[$(date '+%H:%M:%S')] 阶段1: M1 中档冒烟正式轮（~50min）"
    bash "$D/scripts/wsl_lifelong_smoke.sh" 9>&-
    mark M1_DONE
fi

if ! have M2_PASS && ! have M2_FAIL; then
    echo "[$(date '+%H:%M:%S')] 阶段2: M2 回写管道+AMCL 编舞验证（~20min）"
    if bash "$D/scripts/wsl_m2_verify.sh" 9>&-; then mark M2_PASS; else mark M2_FAIL; fi
fi

# M3 stale 臂：复用 M2 留下的默认地图栈（旧图导航 + 事件交错 = stale 语义）
if have M2_PASS && ! have M3_DONE; then
    echo "[$(date '+%H:%M:%S')] 阶段3a: M3 stale 臂（默认图 + pile_mid 事件交错）"
    bash "$D/scripts/wsl_eval_run.sh" \
        "$D/ranger_mini_v3_navigation/tasks/patrol_a.yaml" \
        "$D/experiments/2026-11-11_夜批/pile_mid_stale" \
        "$D/ranger_mini_v3_navigation/scenarios/pile_mid.yaml" 9>&-
    mark M3_STALE_DONE
    echo "[$(date '+%H:%M:%S')] 阶段3b: M3 fresh 臂（自清场+吸收扫描+热换图）"
    bash "$D/scripts/wsl_midtier_run.sh" fresh 9>&-
    mark M3_FRESH_DONE
    mark M3_DONE
fi

if have M2_PASS && ! have M4_DONE; then
    echo "[$(date '+%H:%M:%S')] 阶段4: M4 重档执行器冒烟（~50min）"
    bash "$D/scripts/wsl_heavy_smoke.sh" 9>&-
    mark M4_DONE
fi

if ! have FOURARM_DONE; then
    echo "[$(date '+%H:%M:%S')] 阶段5: 四臂补跑（skip-guard 复用 5 轮，补 ~27 轮，~3h）"
    N_RUNS=8 bash "$D/scripts/wsl_four_arm.sh" 9>&-
    mark FOURARM_DONE
fi

echo "ALL_STAGES_DONE $(date)" >> "$STATE"
echo "NIGHT_BATCH_DONE"
