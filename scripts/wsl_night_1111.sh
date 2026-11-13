#!/bin/bash
# v1 夜批已退役（2026-11-13，由 wsl_night2_1112.sh 接管）。
# 原因：v1 的 M1 判定 ABSORB_SPAWN_FAIL（带正对照真阴性）、M2_FAIL（VM 高龄
# DDS 病）已定案；毒轮归档 archive_失败轮/2026-11-12_四臂毒轮_VM高龄DDS/。
# 本存根防止旧看门狗（automation-46611074，prompt 未换靶）的重拉动作
# 与 v2 形成双批互杀——被拉起时只留痕即退出。历史版本见 git log。
exec >> /tmp/night_1111.log 2>&1
echo "[$(date '+%F %T')] v1 已退役（night2 接管中），本次重拉忽略。"
exit 0
