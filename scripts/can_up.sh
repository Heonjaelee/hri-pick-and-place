#!/usr/bin/env bash
# can0 활성화 후 상태와 실제 트래픽을 확인한다. sudo 비밀번호를 물어볼 수 있다.
set -e
ACTIVATE="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/piper_moveit_ws/piper_reference/ros2_ws/src/piper_ros/can_activate.sh"

if [ ! -f "$ACTIVATE" ]; then
  echo "[can_up] can_activate.sh 없음: $ACTIVATE" >&2
  exit 1
fi

echo "[can_up] can0 1000000 활성화"
bash "$ACTIVATE" can0 1000000

echo
echo "[can_up] 링크 상태 (state UP / ERROR-ACTIVE / bitrate 1000000 확인)"
ip -details link show can0 | sed -n '1,6p'

echo
echo "[can_up] CAN 트래픽 3초 확인"
if timeout 3 candump can0 | head -5 | grep -q .; then
  echo "[can_up] OK: CAN 데이터 수신됨"
else
  echo "[can_up] 경고: CAN 데이터 없음." >&2
  echo "         Piper driver를 실행하지 말고, 전원을 끈 뒤" >&2
  echo "         CAN 케이블과 USB-CAN 연결을 다시 체결할 것." >&2
  exit 2
fi
