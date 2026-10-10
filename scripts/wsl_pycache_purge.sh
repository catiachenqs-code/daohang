#!/bin/bash
# 歼灭陈旧字节码：清 src/build/install 三处 __pycache__，再内容级验证
source ~/ranger_ws/install/setup.bash
find ~/ranger_ws/src/ranger_mini_v3_navigation \
      ~/ranger_ws/install/ranger_mini_v3_navigation \
      ~/ranger_ws/build/ranger_mini_v3_navigation \
      -name "__pycache__" -type d -exec rm -rf {} + 2>/dev/null
find /mnt/d/导航/ranger_mini_v3_navigation -name "__pycache__" -type d -exec rm -rf {} + 2>/dev/null
echo "=== 清完后 import 验证 ==="
PYTHONDONTWRITEBYTECODE=1 python3 -c "import ranger_mini_v3_navigation.eval_runner as m; print('has _send_goal:', hasattr(m, '_send_goal'))"
echo PURGE_DONE
