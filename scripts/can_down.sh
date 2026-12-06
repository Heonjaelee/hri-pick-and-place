#!/usr/bin/env bash
# 종료 시 can0 내리기. 반드시 enable_flag=false 및 ROS 노드 종료 후 실행한다.
set -e
sudo ip link set can0 down
ip link show can0 | sed -n '1p'
echo "[can_down] state DOWN 이면 정상"
