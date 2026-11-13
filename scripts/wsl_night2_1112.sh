#!/bin/bash
# 2026-11-12 夜批 v2（接续 11-11 夜批：M1 判定 FAIL + M2 VM 高龄病失败后的重跑编排）
# 与 v1 差异：①毒轮已归档（none run_3/4/6 → archive_失败轮/，skip-guard 会重跑）；
#            ②VM 已整机重启（治 DDS 高龄病）；③状态文件独立为 state2.txt；
#            ④末尾追加 mapping 模式对照实验（界定 lifelong 吸收失败范围）。
# 阶段：FOURARM 续跑(29轮) → M2 重验 → M3 两臂(门禁 M2) → M4(门禁 M2) → MAPCTRL。
# 惯例：flock 防双开（子进程 9>&- 防锁继承）+ 5 分钟心跳供看门狗判楔死。
exec > /tmp/night2_1112.log 2>&1
D=/mnt/d/导航
STATE=$D/experiments/2026-11-11_夜批/state2.txt
mkdir -p "$D/experiments/2026-11-11_夜批"
touch "$STATE"

exec 9>/tmp/night2_1112.lock
flock -n 9 || { echo "夜批v2已在运行，本次退出"; exit 0; }

mark() { echo "$1 $(date '+%m-%d %H:%M:%S')" >> "$STATE"; }
have() { grep -q "^$1" "$STATE" 2>/dev/null; }

( while true; do
    echo "[hb] $(date '+%H:%M:%S') last=$(tail -1 "$STATE" 2>/dev/null)"
    sleep 300
  done ) >> /tmp/night2_1112.log 9>&- &

echo "=== 夜批v2启动 $(date) 已完成标记: $(grep -c . "$STATE") ==="

if ! have FOURARM_DONE; then
    echo "[$(date '+%H:%M:%S')] 阶段1: 四臂续跑（skip-guard 复用 none run_1/2/5，重跑其余 ~29 轮，~5.5h）"
    N_RUNS=8 bash "$D/scripts/wsl_four_arm.sh" 9>&-
    mark FOURARM_DONE
fi

if ! have M2_PASS && ! have M2_FAIL; then
    echo "[$(date '+%H:%M:%S')] 阶段2: M2 回写管道+AMCL 编舞重验（~20min，VM 已重启）"
    if bash "$D/scripts/wsl_m2_verify.sh" 9>&-; then mark M2_PASS; else mark M2_FAIL; fi
fi

if have M2_PASS && ! have M3_DONE; then
    echo "[$(date '+%H:%M:%S')] 阶段3a: M3 stale 臂（复用 M2 留下的默认图栈）"
    bash "$D/scripts/wsl_eval_run.sh" \
        "$D/ranger_mini_v3_navigation/tasks/patrol_a.yaml" \
        "$D/experiments/2026-11-11_夜批/pile_mid_stale" \
        "$D/ranger_mini_v3_navigation/scenarios/pile_mid.yaml" 9>&-
    mark M3_STALE_DONE
    echo "[$(date '+%H:%M:%S')] 阶段3b: M3 fresh 臂"
    bash "$D/scripts/wsl_midtier_run.sh" fresh 9>&-
    mark M3_FRESH_DONE; mark M3_DONE
fi

if have M2_PASS && ! have M4_DONE; then
    echo "[$(date '+%H:%M:%S')] 阶段4: M4 重档执行器冒烟（~50min）"
    bash "$D/scripts/wsl_heavy_smoke.sh" 9>&-
    mark M4_DONE
fi

if ! have MAPCTRL_DONE; then
    echo "[$(date '+%H:%M:%S')] 阶段5: mapping 模式对照（界定 lifelong 吸收失败范围，~30min）"
    bash "$D/scripts/wsl_lifelong_scan_mapping_ctrl.sh" 9>&-
    mark MAPCTRL_DONE
fi

echo "ALL_PHASE2_DONE $(date)" >> "$STATE"
echo "NIGHT2_DONE"
