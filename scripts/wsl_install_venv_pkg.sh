#!/bin/bash
# 安装 python3-venv（幂等）。用法：printf '%s\n' "<sudo密码>" | bash wsl_install_venv_pkg.sh
# 密码仅从标准输入读取，不写入任何文件。
read -rs PW
echo "$PW" | sudo -S -p '' apt-get install -y --no-install-recommends python3-venv python3.10-venv 2>&1 | tail -5
