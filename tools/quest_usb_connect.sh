#!/usr/bin/env bash
# Quest를 USB로 연결했을 때 PC 서버(8765 영상, 8766 입력)에 붙게 만든다.
#
# Hri_Quest 앱은 ws://127.0.0.1:8765 / 8766 으로 접속한다.
# adb reverse 를 걸면 헤드셋의 127.0.0.1 포트가 USB를 타고 PC로 온다.
# → Wi-Fi, 방화벽, 캠퍼스망 기기간 차단과 무관하게 동작한다.
#
# 사용: bash tools/quest_usb_connect.sh          (연결 + 포트 전달)
#       bash tools/quest_usb_connect.sh --launch (앱 실행 + 접속 로그 보기까지)
PKG="com.DefaultCompany.Hri_Quest"
PORTS=(8765 8766)

echo "== 1. adb 기기 확인 =="
state=$(adb get-state 2>&1)
if [ "$state" != "device" ]; then
  adb devices -l
  echo
  if lsusb | grep -qi "2833:"; then
    echo "  USB에는 Quest가 보이지만 adb로는 안 보인다. 헤드셋에서 확인할 것:"
    echo "   - 헤드셋을 쓰고 'USB 디버깅을 허용하시겠습니까?' 팝업 → '항상 허용' + 허용"
    echo "   - 팝업이 없으면: 케이블을 뽑았다 다시 꽂기 (헤드셋이 켜져 있는 상태에서)"
    echo "   - Meta Horizon 앱 → 기기 → 헤드셋 설정 → 개발자 모드 ON 인지"
    if lsusb -v -d 2833: 2>/dev/null | grep -q "bInterfaceClass *255"; then
      echo "   (adb 인터페이스는 있음 → 승인만 하면 된다)"
    else
      echo "   (지금 USB 인터페이스에 adb가 없음 → 개발자 모드/USB 디버깅이 꺼져 있을 가능성)"
    fi
  else
    echo "  USB에 Quest가 안 보인다. 데이터 케이블인지, 헤드셋이 켜져 있는지 확인."
  fi
  exit 1
fi
adb devices -l | tail -n +2 | grep -v '^$' | sed 's/^/  /'

echo; echo "== 2. 앱 설치 확인 =="
if adb shell pm list packages | grep -q "$PKG"; then
  ver=$(adb shell dumpsys package "$PKG" | grep -m1 -E "lastUpdateTime" | sed 's/^ *//')
  echo "  ✓ $PKG  ($ver)"
else
  echo "  ✗ $PKG 없음. 설치된 사용자 앱:"
  adb shell pm list packages -3 | sed 's/^/    /'
fi

echo; echo "== 3. 포트 전달 (Quest 127.0.0.1 → PC) =="
for p in "${PORTS[@]}"; do
  adb reverse "tcp:$p" "tcp:$p" && echo "  ✓ tcp:$p"
done
adb reverse --list | sed 's/^/    /'

echo; echo "== 4. PC 서버 상태 =="
for p in "${PORTS[@]}"; do
  if ss -tln | grep -q ":$p "; then echo "  ✓ $p 대기 중"; else echo "  ✗ $p 안 떠 있음"; fi
done
echo "  (8765: tools/stream_view.py --quest   8766: tools/quest_monitor.py)"

if [ "$1" = "--launch" ]; then
  echo; echo "== 5. 앱 실행 + 접속 로그 (Ctrl+C 로 종료) =="
  adb logcat -c
  adb shell am force-stop "$PKG"
  adb shell monkey -p "$PKG" -c android.intent.category.LAUNCHER 1 >/dev/null 2>&1
  adb logcat -s Unity:V | grep --line-buffered -iE "connect|websocket|closed|error|QuestSender|VideoReceiver|eye"
fi

echo
echo "※ 헤드셋을 재부팅하거나 케이블을 다시 꽂으면 3번(포트 전달)을 다시 해야 한다."
