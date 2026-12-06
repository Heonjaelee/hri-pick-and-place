#!/usr/bin/env bash
# piper_pick_place 패키지만 다시 빌드한다.
set -e
source /opt/ros/humble/setup.bash
source "$HOME/ws_moveit2/install/setup.bash"
cd "$HOME/piper_moveit_ws"
colcon build --packages-select piper_pick_place
echo
echo "[build] 완료. 새 터미널에서:"
echo "  source ~/piper_moveit_ws/install/setup.bash"
