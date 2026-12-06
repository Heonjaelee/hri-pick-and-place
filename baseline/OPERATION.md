# Quest Pro 수동 텔레옵 — 최종 조작 방법 (2026-10-29)

Meta Quest Pro 앱 `kr.ac.dgist.piper.manualbaseline` v0.4 / v0.5 (같은 `controller_input` 형식) ↔ PC 서버 `baseline/server/baseline_server.py` ↔ AgileX Piper.
앱은 컨트롤러 신호만 보내고, **모든 로봇 동작은 PC 서버가 정한다** (`map_controller_input()`).
2026-10-29 실기에서 홈 스위치·x/y/z 이동·회전·기울임(pitch)·그리퍼를 확인했다 (Y 정지만 미검증). 프로토콜 상세는 `docs/MANUAL_APP_REQUIREMENTS.md`.

---

## 1. 준비 (순서대로)

| # | 할 일 | 확인 방법 |
|---|---|---|
| 1 | Piper 전원 ON, 비상정지 해제, USB-CAN 어댑터 ↔ 팔 케이블 연결 | `candump can0` 에 프레임이 계속 찍혀야 한다 (안 찍히면 전원/케이블 문제) |
| 2 | CAN 올리기 (**sudo, 직접 실행**) | `ip link show can0` → `state UP` |
| 3 | 헤드셋을 PC 에 USB 연결 | `~/ugrp2026/tools/bin/adb devices` 에 `device` (반드시 래퍼 adb) |
| 4 | 팔을 영점(접힌) 자세 근처에 둔다 | 서버 보고줄 `robot outside(…)` 로 시작하면 정상 |

```bash
sudo ip link set can0 down; sudo ip link set can0 type can bitrate 1000000 && sudo ip link set can0 up
```

## 2. PC 실행 (터미널 2개)

```bash
cd ~/ugrp2026/ugrp_hri && bash baseline/server/run_piper_driver.sh
```
```bash
cd ~/ugrp2026/ugrp_hri && bash baseline/server/run_teleop.sh --execute
```

- 드라이버가 `can0 is loss` 로 바로 죽으면 팔이 CAN 프레임을 안 보내는 것 → 1번 확인.
- 서버는 `--execute` 로 뜰 때 `/enable_flag true` 를 스스로 보내 모터를 켠다. **드라이버를 다시 띄웠으면 서버도 다시 띄운다** (아니면 명령이 전부 버려진다).
- `--execute` 를 빼면 팔은 안 움직이고 매핑 결과만 보고줄에 보인다 (방향 확인용).
- 서버 시작 메시지에 `실행=켬 (★ 팔이 움직인다)`, `adb reverse 8765/8766 설정됨` 이 보여야 한다.

## 3. 헤드셋

1. **양쪽 컨트롤러를 먼저 깨운다** (버튼 아무거나).
2. 헤드셋을 **쓴 채로** 앱을 실행한다. 카메라 영상이 보이면 서버와 붙은 것 (보고줄 `video:1 cmd:1`, `pk` 증가).
3. 화면이 정면에 없으면 오른쪽 컨트롤러 **Meta 버튼 길게** → 시점 재설정.
4. **헤드셋을 벗으면 절전 → 앱 일시정지 → 입력이 PC 에 전혀 안 간다.** 로봇을 직접 보면서 조작하려면 쓴 채로 아래를 보거나, 아래 명령으로 근접 센서를 "착용 중" 으로 고정한다 (끝나면 두 번째 명령으로 복원).

```bash
~/ugrp2026/tools/bin/adb shell am broadcast -a com.oculus.vrpowermanager.prox_close
```
```bash
~/ugrp2026/tools/bin/adb shell am broadcast -a com.oculus.vrpowermanager.automation_disable
```

## 4. 조작표

**오른쪽 그립(데드맨)을 쥐고 있는 동안만** 팔이 움직인다. 놓으면 그 자리에서 멈춘다.

| 입력 | 동작 | 수치 |
|---|---|---|
| 오른쪽 **그립** (아날로그 > 0.5) | 데드맨. 쥐는 순간 현재 자세를 기준으로 잡는다 | — |
| 오른쪽 **스틱 앞/뒤** | +x / −x (팔 앞쪽이 +x) | 20 mm/s (최대 기울기) |
| 오른쪽 **스틱 좌/우** | y (기본: 스틱 오른쪽 = −y) | 20 mm/s |
| 오른쪽 **트리거** (> 0.5) 쥔 채 스틱 앞/뒤 | z 위/아래 (이때 x, y 는 멈춤) | 20 mm/s |
| 왼쪽 **스틱 좌/우** | 그리퍼 회전 (yaw) | 30 °/s, 허용 30°~330° (기본 90° = 위에서 내려봄) |
| 왼쪽 **스틱 앞/뒤** | 그리퍼 기울임 (pitch, 공구 기준) | 30 °/s, 허용 ±45° (0° = 정확히 아래). 홈 자세에서는 관절 5 한계로 약 ±35°에서 멈춤. 2026-10-29 실기 확인, 기본 방향 그대로 사용 |
| 오른쪽 **A** (누르고 있는 동안) | 그리퍼 닫기 | 20 mm/s, 최소 0 mm |
| 오른쪽 **B** (누르고 있는 동안) | 그리퍼 열기 | 20 mm/s, 최대 70 mm |
| 그립 쥔 채 왼쪽 **X 두 번** (0.6 s 안에) | **홈 스위치**: 영점 자세 경유 → (250, 0, 205) mm, 그리퍼 55 mm 열림, yaw 90° | 영점 밖(반경 < 200 mm)에서만 동작, 약 5 s |
| 왼쪽 **Y** (누르고 있는 동안) | **정지 래치**: 그 자리에 멈추고 홈 이동도 중단. 그립을 **완전히 놓았다가** 다시 쥐면 풀린다 | 실기 미검증 (시뮬레이터만 통과) |

- 스틱 중립 잡음 ±0.15 는 무시한다.
- 회전이 관절 6 한계(±120°)에 닿거나 기울임이 관절 5 한계(±70°)에 닿으면 그 자세 변화만 멈추고 이동은 계속된다.
- 홈 스위치는 기울임을 0°(top-down)로 되돌린다. 기울임은 관절 제어(기본 `--ctrl joint`)에서만 동작한다.
- 다시 쥘 때 그리퍼 폭은 유지된다 (물건을 쥔 채 놓았다 쥐어도 안 벌어진다).
- 방향이 반대로 느껴지면 서버만 다시 띄운다: `bash baseline/server/run_teleop.sh --execute --invert side` (`fwd,side,up,yaw,pitch` 쉼표 구분).

## 5. 서버가 강제하는 안전 한계

| 항목 | 값 | 의미 |
|---|---|---|
| 작업 반경 | 182 ~ 418 mm (base 기준 수평, 2026-10-29 1.1배 확대) | 밖으로 나가는 명령은 무시 (안쪽으로는 돌아올 수 있음). 실제로는 IK 가 먼저 막는다: top-down 자세로 z≈205 에서 r≈400, z≤180 에서 r≈418 까지 |
| 높이 z | 160 ~ 237.55 mm (플랜지) | 보드면 + 20 mm 아래로는 안 내려감 |
| 선행 한계 | 15 mm | 팔이 막혀 못 따라오면 목표를 더 밀지 않는다 |
| 입력 끊김 | 0.3 s | 패킷이 끊기면 데드맨을 놓은 것으로 본다 (정지 래치는 유지) |
| 게이팅 | 오른쪽 컨트롤러 연결 + 앱 포커스 + 앱 비일시정지 | 하나라도 아니면 데드맨 무효 (`--require-worn` 으로 착용까지 요구 가능) |
| 홈 스위치 | 영점 밖에서만, 낮은 자세면 먼저 수직 상승 | 조작 중(작업 영역 안)에는 안 먹는다 |

## 6. 보고줄 읽는 법 (서버 터미널, 1 초마다)

```
[  361s] cam8162 video:1/8124  cmd:1 pk827 st3572  fwd+0.00 side-0.00 up+0.00 yaw-0.00 [D.....VW]  age 0.0s  robot engaged(250,0,205)mm yaw90 grip54 sent13 ikfail0 stale0 home1
```

| 조각 | 뜻 |
|---|---|
| `video:1/8124` `cmd:1 pk827` | 영상 클라이언트 1 / 보낸 프레임, 명령 클라이언트 1 / 받은 패킷 수. **`pk` 가 안 늘면 헤드셋이 절전**이다 |
| `fwd side up yaw pit` | 매핑된 축 명령 (−1 ~ +1), pit = 기울임 |
| `[DSOCXTVW]` | D 데드맨, S 정지, O 열기, C 닫기, X 홈버튼, T 트리거(z 모드), V 유효(컨트롤러·포커스), W 착용. 해당 없으면 `.` |
| `age` | 마지막 패킷 후 경과 시간 (0.3 s 넘으면 데드맨 해제) |
| `robot <상태>` | `no_pose` 피드백 없음 / `outside` 작업 영역 밖(영점) / `homing` 홈 이동 중 / `idle` 대기 / `engaged` 조작 중 / `stopped` Y 정지 래치 |
| `(x,y,z)mm yaw pitch grip` | 현재 플랜지 위치, 회전, 기울임, 그리퍼 폭 |
| `sent ikfail stale home` | 보낸 관절 명령 수, IK 실패 수, 끊김 틱 수, 홈 스위치 횟수 |

받은 패킷 원문은 `baseline/logs/baseline_packets_<시각>.jsonl` 에 전부 기록된다.

## 7. 종료

1. 그립을 놓고 헤드셋 앱을 닫는다 (안 닫아도 무방, 자동 재접속).
2. 서버 터미널 Ctrl+C (앱이 붙어 있어도 1 초 안에 끝난다) → 드라이버 터미널 Ctrl+C.
3. 필요하면 CAN 내리기: `sudo ip link set can0 down`.
   드라이버를 끄면 팔 모터는 켜진 채 남는다. 수동으로 끄려면 드라이버가 떠 있는 상태에서 아래 명령 (ROS 환경을 같이 맞춰야 한다):

```bash
cd ~/ugrp2026/ugrp_hri && source /opt/ros/humble/setup.bash && ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1 bash scripts/piper_enable.sh false
```

## 8. 문제 해결

| 증상 | 원인 | 조치 |
|---|---|---|
| 드라이버가 `can0 is loss` 로 종료 | 팔이 CAN 프레임을 안 보냄 (전원 OFF, 케이블) | `candump can0` 로 확인 후 전원·케이블 |
| 스위치는 인식되는데(`[robot] 스위치…`) 팔이 꼼짝 안 함 | 드라이버가 enable 안 됨 | 서버 재시작 (자동 enable), 또는 7절 명령에서 `false` 대신 `true` |
| `pk` 가 0 이거나 안 늘어남 | 헤드셋 절전(벗음) → 앱 일시정지 | 쓴 채로 조작하거나 3절의 prox_close |
| `cmd:0 video:0` | adb reverse 안 됨 / 앱 미실행 | `adb devices` 확인 후 서버 재시작 (reverse 자동 설정), 앱 실행 |
| 보고줄에 `V` 가 안 뜸 | 오른쪽 컨트롤러 절전 또는 앱 포커스 아님 | 컨트롤러 깨우기, 앱을 전면으로 |
| 홈 스위치가 안 먹음 | 작업 영역 안(반경 ≥ 182 mm)에 있음 | 홈 스위치는 영점에서만. 조작 중에는 그립으로 이동 |
| 회전이 한쪽으로만 가다 멈춤 | 관절 6 한계 | 반대 방향으로 돌린다 (범위 30°~330°, 관절 1 각도에 따라 이동) |
| 베이스 왼쪽(+y) 멀리나 멀리 뻗은 낮은 자세에서 팔이 더 안 감 (`ikfail` 증가) | 관절 한계 (왼쪽 방위각 ≈ +60° 이상은 yaw 90°로는 관절 6이 넘침, 멀리·낮게는 관절 5) | 그리퍼를 시계방향으로 돌리거나(yaw 감소) 조금 높이거나 가까이 당긴다. 서버는 못 가는 목표를 되돌리고 그 자리를 유지한다 |
| 방향이 반대 | 부호 | `--invert side` / `--invert yaw` 등 |
| 헤드셋 인증 팝업 | 래퍼가 아닌 adb 사용 | 항상 `~/ugrp2026/tools/bin/adb` |
| `/dev/video0 를 열 수 없다` / `카메라 프레임 없음` | 다른 서버 인스턴스가 카메라를 잡고 있거나, 카메라가 USB 에서 다시 잡혀 번호가 바뀜 | 이전 서버를 먼저 끝낸다 (`ps aux \| grep baseline_server`). 서버는 기본(`--device auto`)으로 oCamS 노드를 스스로 찾는다 |

## 9. 서버 옵션 (자주 쓰는 것)

| 옵션 | 기본 | 뜻 |
|---|---|---|
| `--execute` | 꺼짐 | 팔을 실제로 움직인다 |
| `--speed-mm-s` | 20 | 이동 속도 (스틱 최대 기울기) |
| `--yaw-deg-s` | 30 | 회전 속도 |
| `--pitch-deg-s` | 30 | 기울임 속도 (범위 ±45°) |
| `--joint-speed` | 20 | 드라이버 관절 속도 % |
| `--invert fwd,side,up,yaw,pitch` | 없음 | 축 방향 반전 |
| `--require-worn` | 꺼짐 | 착용 중일 때만 데드맨 인정 |
| `--home-pose "x,y,z"` | 250,0,205 | 홈 스위치 도착 자세 (mm) |
| `--no-video` | 꺼짐 | 카메라 송신 끄기 (입력만 시험) |
| `--device` | auto | 카메라 장치. auto 는 oCamS 를 자동 탐지, 필요하면 `/dev/videoN` 지정 |
| `--record 경로` | logs/ 자동 | 패킷 기록 파일 |

헤드셋 없이 시험: `~/ugrp2026/envs/ugrp_hri/bin/python baseline/server/fake_controller_input.py 3 1 0 0 0 0` (3 초 그립 + 앞으로; 인자 fwd side up yaw pitch),
로봇·ROS 없이 로직 검증: `~/ugrp2026/envs/ugrp_hri/bin/python baseline/server/test_bridge_sim.py`.
