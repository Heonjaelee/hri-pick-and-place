#!/usr/bin/env bash
# 사용법: piper_enable.sh [true|false]   (기본 true)
set -e
VAL="${1:-true}"
ros2 topic info /enable_flag
ros2 topic pub --once /enable_flag std_msgs/msg/Bool "{data: $VAL}"
echo "[piper_enable] enable_flag=$VAL"
