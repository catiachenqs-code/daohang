#!/bin/bash
echo "=== tail -35 /tmp/sim.log ==="
tail -35 /tmp/sim.log
echo ""
echo "=== 错误/警告关键词 ==="
grep -inE "error|fail|fatal|abort|cannot|unable" /tmp/sim.log | head -15
