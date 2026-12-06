#!/usr/bin/env bash
# Piper ROS 드라이버 실행 (이 PC: piper_sdk 는 ~/ugrp2026/pydeps/driver 에 있다 — 시스템 python3 용).
# 사용: bash baseline/server/run_piper_driver.sh          (앞에서 실행, Ctrl+C 로 종료)
#       CAN 이 up 이어야 한다: sudo ip link set can0 type can bitrate 1000000 && sudo ip link set can0 up
source /opt/ros/humble/setup.bash
source "$HOME/ugrp2026/piper_moveit_ws/piper_reference/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1
export PYTHONPATH="$HOME/ugrp2026/pydeps/driver${PYTHONPATH:+:$PYTHONPATH}"
exec ros2 run piper piper_single_ctrl --ros-args -p can_port:=can0 -p auto_enable:=false \
     -p gripper_exist:=true -p gripper_val_mutiple:=1
