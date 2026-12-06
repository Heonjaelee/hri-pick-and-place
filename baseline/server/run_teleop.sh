#!/usr/bin/env bash
# Quest 앱(v0.4 controller_input) ↔ Piper 텔레옵 서버 실행. 드라이버(baseline/server/run_piper_driver.sh)는 따로 띄운다.
#   bash baseline/server/run_teleop.sh                 # 로봇 위치만 읽음 (팔 안 움직임), 카메라 송신 + 매핑 표시
#   bash baseline/server/run_teleop.sh --execute       # ★ 팔이 움직인다 (기본 20 mm/s, 회전 30 °/s)
#   bash baseline/server/run_teleop.sh --execute --speed-mm-s 30 --invert side   # 옵션은 그대로 전달
set -e
cd "$(dirname "$0")/../.."     # ugrp_hri/
source /opt/ros/humble/setup.bash
source "$HOME/ugrp2026/piper_moveit_ws/piper_reference/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1
A="$HOME/ugrp2026/tools/bin/adb"
if "$A" get-state >/dev/null 2>&1; then
  "$A" reverse tcp:8765 tcp:8765 >/dev/null && "$A" reverse tcp:8766 tcp:8766 >/dev/null && echo "adb reverse 8765/8766 설정됨"
else
  echo "헤드셋이 adb 에 안 보인다 (USB / 래퍼 adb 확인)" >&2
fi
exec "$HOME/ugrp2026/envs/ugrp_hri/bin/python" -u baseline/server/baseline_server.py --ros "$@"
