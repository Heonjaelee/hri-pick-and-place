#!/usr/bin/env bash
# 모든 Piper 터미널에서 공통으로 source 한다.
#   source ~/ugrp2026/ugrp_hri/scripts/piper_env.sh
# 순서: conda 환경 → ROS → 드라이버 워크스페이스. 설치·캐시는 모두 ugrp2026 안에 둔다.
UGRP_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
export UGRP_ROOT

source "$HOME/anaconda3/etc/profile.d/conda.sh"
conda activate "$UGRP_ROOT/envs/ugrp_hri"          # PYTHONNOUSERSITE=1 은 환경 변수로 걸려 있음

source /opt/ros/humble/setup.bash
source "$UGRP_ROOT/piper_moveit_ws/piper_reference/ros2_ws/install/setup.bash"
# ws_moveit2, piper_moveit_ws/install 은 이전 PC(/home/ugrp32) 경로로 빌드된 것이라 source 하지 않는다.

export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1

# 홈 밖으로 새지 않게
export PIP_CACHE_DIR="$UGRP_ROOT/.cache/pip"
export CONDA_PKGS_DIRS="$UGRP_ROOT/.cache/conda_pkgs"
export YOLO_CONFIG_DIR="$UGRP_ROOT/.cache/ultralytics"
# adb 키는 $UGRP_ROOT/.android — tools/bin/adb 가 HOME 을 바꿔 실행한다
export PATH="$UGRP_ROOT/tools/bin:$UGRP_ROOT/tools/platform-tools:$PATH"
# ROS 의 launch_testing pytest 플러그인이 pytest 9 와 맞지 않음
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1

cd "$UGRP_ROOT/ugrp_hri"
echo "[piper_env] UGRP_ROOT=$UGRP_ROOT ROS_DOMAIN_ID=$ROS_DOMAIN_ID ROS_LOCALHOST_ONLY=$ROS_LOCALHOST_ONLY"
