#!/bin/bash
echo "=== map_server ==="
grep -E "map_server" /tmp/nav.log | tail -5
echo ""
echo "=== 地图加载成功标志 ==="
grep -iE "Read a|map_io" /tmp/nav.log | tail -3
echo ""
echo "=== lifecycle manager 状态 ==="
grep -E "lifecycle_manager" /tmp/nav.log | tail -8
echo ""
echo "=== bt_navigator ==="
grep -E "bt_navigator" /tmp/nav.log | tail -5
echo ""
echo "=== amcl 后续 ==="
grep -E "amcl-2" /tmp/nav.log | tail -5
