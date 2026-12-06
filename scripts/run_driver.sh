#!/usr/bin/env bash
# Piper 드라이버 실행. piper_sdk·python-can 은 시스템 파이썬용으로 ugrp2026/pydeps/driver 에 있다.
# 실행 뒤 다른 터미널에서 반드시: scripts/piper_enable.sh true
UGRP_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source /opt/ros/humble/setup.bash
source "$UGRP_ROOT/piper_moveit_ws/piper_reference/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1
export PYTHONPATH="$UGRP_ROOT/pydeps/driver:$PYTHONPATH"
exec ros2 run piper piper_single_ctrl --ros-args -p can_port:=can0 -p auto_enable:=false \
     -p gripper_exist:=true -p gripper_val_mutiple:=1
