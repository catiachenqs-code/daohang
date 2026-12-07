#!/bin/bash
# 2027 项目的 Python 分析/规划依赖放进独立 venv，不污染 ROS 系统 Python（ROS 依赖 numpy 1.21.x）。
# 不需要 sudo。可在本机 WSL 与实验室服务器重复执行。
VENV="${1:-$HOME/venvs/nav2027}"
if ! python3 -m venv "$VENV" 2>/dev/null; then
  echo "[错误] python3 -m venv 失败，需要先安装 python3-venv（sudo apt-get install python3-venv）"; exit 1
fi
"$VENV/bin/pip" install -q --upgrade pip
"$VENV/bin/pip" install -q numpy scipy open3d pin 2>&1 | tail -5
echo "== 核对 =="
"$VENV/bin/python" - <<'PY'
import importlib
for m in ("numpy","scipy","open3d","pinocchio"):
    try:
        mod = importlib.import_module(m)
        print("  [有]", m, getattr(mod, "__version__", ""))
    except Exception as e:
        print("  [无]", m, type(e).__name__, e)
PY
