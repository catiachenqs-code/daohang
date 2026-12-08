#!/usr/bin/env bash
# 通用证据采集：<run_dir> <case_dir_name> <out_txt>
R="$1"; CASE="$2"; OUTTXT="$3"
C="$R/$CASE"
{
echo "=== [1] telemetry.json ==="
cat "$C/telemetry.json" 2>/dev/null
echo
echo "=== [2] manager.log 全文 ==="
cat "$C/manager.log" 2>/dev/null
echo
echo "=== [3] targetperception.log 全文 ==="
cat "$R/targetperception.log" 2>/dev/null
echo
echo "=== [4] stationplan.log 全文 ==="
cat "$R/stationplan.log" 2>/dev/null
echo
echo "=== [5] nav2_safe.log 碰撞监控关键行 ==="
grep -n -E "PolygonStop|PolygonSlow|Robot to stop|Robot to continue|Failed to make progress|Goal was canceled|spin" "$R/nav2_safe.log" | head -60
echo
echo "=== [6] docking.log 关键行（phase/来源/失败） ==="
grep -n -E "phase=2|why=|FAIL|失败|超时|lost|保持校验|精对准" "$R/docking.log" | head -60
echo "--- docking.log 尾 15 行 ---"
tail -15 "$R/docking.log"
echo
echo "=== [7] Traceback 计数 ==="
grep -rc "Traceback" "$R" 2>/dev/null | grep -v ":0" || echo "no Traceback"
} > "$OUTTXT" 2>&1
echo done
