#!/bin/bash
echo "== queue.log 全量 =="; cat /tmp/queue.log 2>/dev/null | tail -30
echo "== 高 CPU 进程 (sim/ros 相关) =="
ps aux --sort=-%cpu | grep -Ei 'ign|ros|nav|gz |ruby' | grep -v grep | head -8
echo "== 矩阵父进程状态 =="; ps -o pid,stat,etime,args -p $(pgrep -f "[w]sl_matrix_run" | head -1) 2>/dev/null
echo "== 当前时间 =="; date '+%F %T'
