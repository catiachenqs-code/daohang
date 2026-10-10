#!/bin/bash
# WSL Ubuntu-22.04 首次初始化：创建日常用户 + 设默认用户 + 开 systemd
set -e

if awk -F: '$3==1000 {found=1} END {exit !found}' /etc/passwd; then
  echo "USER_EXISTS: $(awk -F: '$3==1000 {print $1}' /etc/passwd)"
else
  useradd -m -G sudo -s /bin/bash <user>
  echo "USER_CREATED: <user>"
fi

cat >/etc/wsl.conf <<'EOF'
[user]
default=<user>

[boot]
systemd=true
EOF
echo "WSL_CONF_OK"
ls /home
