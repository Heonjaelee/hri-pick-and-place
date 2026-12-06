# Piper 수동 텔레옵 — Quest 앱 v0.4/v0.5 (원시 신호) ↔ PC 서버 (2026-10-28, 10-29 갱신)

앱 `kr.ac.dgist.piper.manualbaseline` v0.4 (v0.5 도 같은 형식, `app_version` 만 다름) 는 **컨트롤러 원시 신호만** 보내고, 로봇 동작은 전부
PC 의 `ugrp_hri/baseline/server/baseline_server.py` 가 정한다 (`map_controller_input()` 한 함수).
APK 사본: `ugrp_hri/baseline/app/v0.4.apk`, 실측 패킷: `baseline/logs/v04_capture.jsonl`.

## 1. 앱 → PC : `ws://127.0.0.1:8766`, 텍스트 JSON, 24 Hz, `type:"controller_input"`

```
top:    protocol 1, app_version "0.4", session_id, challenge(PC manual_status 의 것을 되돌림), sequence,
        sample_sequence, timestamp_ms, app_focused, app_paused, headset_present, headset_worn,
        video_connected, video_fresh, status_fresh, pose_space
left:   connected, position_tracked, orientation_tracked, stick_x, stick_y (-1..1), trigger, grip (0..1),
        stick_pressed, trigger_pressed, grip_pressed, stick_touched, trigger_touched, thumb_rest_touched,
        index_near_touch, thumb_near_touch, index_curl, index_slide, index_force, thumb_rest_force, stylus_force,
        position_m{x,y,z}, linear_velocity_m_s, angular_velocity_rad_s, rotation_xyzw,
        stick_press_count, stick_release_count, button_x, button_y, menu_pressed, button_x_touched,
        button_y_touched, button_x_press_count, button_x_release_count, button_y_press_count, ...
right:  위와 같고 button_a, button_b (+ _touched, _press_count, _release_count)
```
앱은 PC 의 `manual_status` 를 파싱해 `challenge` 를 되돌린다 (`status_fresh` true 확인됨).
영상은 `ws://127.0.0.1:8765` 로 받는다 (바이너리 메시지 하나 = JPEG 한 장, v0.3 과 동일).

## 2. PC 매핑 (baseline_server.py `map_controller_input`, 바꾸려면 여기만)

| 컨트롤러 | 로봇 |
|---|---|
| 오른쪽 그립 (grip > 0.5) | 데드맨 — 쥐고 있는 동안만 움직인다 |
| 오른쪽 스틱 앞/뒤 | +x / −x (베이스 앞/뒤) |
| 오른쪽 스틱 좌/우 | y (기본: 스틱 오른쪽 → −y = 로봇의 오른쪽, `--invert side` 로 반전) |
| 오른쪽 트리거 (> 0.5) + 스틱 앞/뒤 | +z / −z (이때 x, y 는 0) |
| 오른쪽 A / B | 그리퍼 닫기 / 열기 (누르고 있는 동안 20 mm/s) |
| 왼쪽 스틱 좌/우 | 그리퍼 회전 30 °/s (기본: 스틱 오른쪽 → 시계방향, `--invert yaw`). 기본 90°, 허용 30°~330°; 관절 6 한계에 닿으면 회전만 멈추고 이동은 계속 |
| 왼쪽 스틱 앞/뒤 | 그리퍼 기울임(pitch, 공구 기준 RPY pitch) 30 °/s, 허용 ±45° (0 = top-down, `--invert pitch`). 관절 5 한계에 닿으면 기울임만 멈추고 이동은 계속. 홈 스위치가 0°로 되돌림. joint 제어에서만 |
| 데드맨 + 왼쪽 X 두 번 (0.6 s 안) | 영점 → (250, 0, 205) mm 스위치 (작업 공간 밖일 때만; `button_x_press_count` 로 셈) |
| 왼쪽 Y (누르고 있는 동안) | 래치 정지 — 실제로 데드맨을 놓은 패킷이 와야 풀린다. 홈 이동(영점 경유) 중에도 그 자리에 세운다 |
| 왼쪽 그립·트리거, 스틱 클릭, 메뉴 | 안 씀 |

게이트: `right.connected` 가 false 이거나 `app_focused` false / `app_paused` true 면 데드맨 무효.
`--require-worn` 을 주면 `headset_worn` 도 요구. 패킷이 0.3 s 끊기면 데드맨을 놓은 것으로 본다 (보고줄 `stale`).
안전: 데드맨을 놓는 순간 현재 자세를 한 번 더 보내 세운다. 적분 목표는 실제 자세보다 15 mm 이상 앞서지 못한다(막히면 밀지 않음).
반경 0.19~0.418 m (2026-10-29 1.1배 확대), 높이 160~237.5 mm 밖으로는 못 나가고, 밖에서 engage 하면 튀지 않고 안쪽으로만 돌아올 수 있다.
그리퍼 명령 폭은 첫 피드백으로 초기화한 뒤 A/B 로만 바뀐다(다시 쥐어도 물건을 놓지 않음). 서버는 127.0.0.1 에만 열린다.
v0.3 패킷(`manual_input`)이 오면 자동으로 예전 매핑(`map_manual_input`, 부호는 10-27~28 검증 그대로)을 쓴다.

## 3. 실행 순서 (이 PC)

1. Piper 전원 → CAN (sudo, 사용자가 실행):
   ```bash
   sudo ip link set can0 down; sudo ip link set can0 type can bitrate 1000000 && sudo ip link set can0 up
   ```
2. 드라이버: `cd ~/ugrp2026/ugrp_hri && bash baseline/server/run_piper_driver.sh`
3. 서버 (ROS 소스·adb reverse 포함): `cd ~/ugrp2026/ugrp_hri && bash baseline/server/run_teleop.sh --execute`
   - 서버가 `--execute` 로 뜨면 `/enable_flag true` 를 스스로 보낸다 (드라이버는 auto_enable=false 라 이 플래그 전에는 모든 관절 명령을 버림). 드라이버를 다시 띄웠으면 서버도 다시 띄울 것.
   - 팔을 안 움직이고 매핑만 보려면 `--execute` 없이. 속도 `--speed-mm-s`, 회전 `--yaw-deg-s`, 반전 `--invert side,yaw`.
4. 헤드셋: **양쪽 컨트롤러를 먼저 깨운 뒤** 앱 실행 (`adb shell monkey -p kr.ac.dgist.piper.manualbaseline -c android.intent.category.LAUNCHER 1`).
   항상 `~/ugrp2026/tools/bin/adb` 래퍼 사용.
5. 보고줄 읽기: `fwd side up yaw [DSOCXTVW]` = 데드맨·정지·열기·닫기·X·트리거z·컨트롤러·착용,
   `robot <state>(x,y,z)mm yaw.. grip.. sent.. ikfail.. stale.. home..`.

## 4. 검증 순서
1. `--execute` 없이: 그립을 쥐면 `D`, 스틱에 따라 fwd/side/up/yaw/pit 값, 왼쪽 스틱에 yaw(좌/우)·pit(앞/뒤) 값이 뜨는지.
2. `--execute`: 영점에서 그립 + X 두 번 → "스위치" 출력 후 (250, 0, 205) 도착 → 그립 쥔 채 스틱 이동,
   트리거 + 앞/뒤로 z, 왼쪽 스틱으로 그리퍼 회전, A/B 그리퍼. 방향이 반대면 `--invert`.
