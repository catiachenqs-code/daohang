#!/bin/bash
echo "== 队列实例数（应为 1）=="; pgrep -af "[w]sl_batch_queue"
echo "== 矩阵日志候选 =="; ls -la /tmp/*.log 2>/dev/null | head -8
echo "== 矩阵日志尾部 =="; tail -25 /tmp/matrix_run.log 2>/dev/null || tail -25 /tmp/matrix.log 2>/dev/null || echo NOT_FOUND
echo "== WSL uptime ==" ; ps -o etime= -p 1 2>/dev/null
