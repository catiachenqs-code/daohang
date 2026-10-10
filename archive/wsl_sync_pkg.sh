#!/bin/bash
# Windows 主本 → WSL 工作区 同步（symlink-install 下 .py 源文件即时生效，无需重建）
SRC_WIN=/mnt/d/导航/ranger_mini_v3_navigation
SRC_WSL=~/ranger_ws/src/ranger_mini_v3_navigation
cp -v "$SRC_WIN/ranger_mini_v3_navigation/"*.py "$SRC_WSL/ranger_mini_v3_navigation/"
echo ---VERIFY---
grep -n "from action_msgs.msg import GoalStatus" \
    "$SRC_WSL/ranger_mini_v3_navigation/eval_runner.py"
python3 -c "import ast; ast.parse(open('$SRC_WSL/ranger_mini_v3_navigation/eval_runner.py').read()); print('PY_SYNTAX_OK')"
echo SYNC_DONE
