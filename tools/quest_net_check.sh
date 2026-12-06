#!/usr/bin/env bash
# Quest(USB 연결) 입장에서 PC의 8765/8766 에 닿는지 확인한다.
# 사용: bash tools/quest_net_check.sh [PC_IP]
PC_IP="${1:-10.8.143.41}"

echo "== 1. Quest 연결 =="
if ! adb get-state >/dev/null 2>&1; then
  echo "  Quest가 adb로 안 보인다. USB 연결 후 헤드셋에서 'USB 디버깅 허용'을 승인할 것."
  adb devices -l; exit 1
fi
adb devices -l | tail -n +2 | grep -v '^$'

echo; echo "== 2. Quest Wi-Fi 주소 =="
QIP=$(adb shell ip -4 -o addr show wlan0 2>/dev/null | awk '{print $4}')
echo "  Quest wlan0: ${QIP:-(없음 — Wi-Fi 미연결)}"
echo "  PC 대상:     $PC_IP"

echo; echo "== 3. Quest → PC ping =="
if adb shell ping -c 3 -W 2 "$PC_IP" >/tmp/qping.txt 2>&1; then
  grep -E "packets|rtt" /tmp/qping.txt | sed 's/^/  /'
else
  sed 's/^/  /' /tmp/qping.txt | tail -3
  echo "  ✗ ping 실패 — Wi-Fi AP가 기기 간 통신을 막고 있을 가능성(client isolation)."
fi

echo; echo "== 4. Quest → PC 포트 =="
for port in 8765 8766; do
  if adb shell "toybox nc -z -w 3 $PC_IP $port" >/dev/null 2>&1; then
    echo "  ✓ $port 열림"
  else
    echo "  ✗ $port 닫힘 — PC에서 서버가 떠 있는지, 방화벽(ufw)이 막는지 확인"
  fi
done
