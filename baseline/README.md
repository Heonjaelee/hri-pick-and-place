# baseline — Quest Pro 수동 텔레옵(manualbaseline) 산출물 모음

2026-10-27 ~ 10-29 에 걸쳐 만든 Quest 앱 ↔ PC ↔ Piper 텔레옵 관련 파일을 한곳에 모았다 (2026-10-29 정리).
공용 라이브러리(`tools/kinematics.py`, `tools/board_robot_calib.py`, `tools/place_calib.py`, `tools/video_stream.py`)는
캘리브레이션 도구도 함께 쓰므로 `tools/` 에 그대로 있다.

| 폴더 | 내용 |
|---|---|
| `server/` | `baseline_server.py` (PC 서버: 영상 8765, 입력 8766, v0.4/v0.5 매핑, 로봇 제어), `run_teleop.sh`, `run_piper_driver.sh`, `fake_controller_input.py` (가짜 헤드셋), `test_bridge_sim.py` (ROS 없는 시뮬레이터 검증) |
| `legacy/` | v0.3 시절 `manual_teleop.py`, `fake_manual_input.py`, 서버 백업 `baseline_server.py.bak_v03` / `.bak_review` |
| `docs/` | `MANUAL_APP_REQUIREMENTS.md` (앱 v0.4/v0.5 프로토콜·매핑·실행 절차), `unity_license_check.log` |
| `app/` | `v0.3.apk`, `v0.4.apk` 와 각 추출물 `*_extract/` (v0.5 는 헤드셋에만 설치됨, 패킷 형식은 v0.4 와 동일) |
| `logs/` | 패킷 기록 `baseline_packets_*.jsonl`, `v04_capture.jsonl`, `v04_server.log`, `stick_test*.jsonl`, `manual_teleop.jsonl` — 서버는 새 기록을 이 폴더에 쓴다 |

**조작 방법 전체: [`OPERATION.md`](OPERATION.md)** (준비 → 실행 → 헤드셋 → 조작표 → 안전 한계 → 보고줄 → 종료 → 문제 해결).

## 실행
```bash
sudo ip link set can0 down; sudo ip link set can0 type can bitrate 1000000 && sudo ip link set can0 up   # 사용자가 실행
cd ~/ugrp2026/ugrp_hri && bash baseline/server/run_piper_driver.sh        # 터미널 1
cd ~/ugrp2026/ugrp_hri && bash baseline/server/run_teleop.sh --execute    # 터미널 2 (★ 팔이 움직인다, /enable_flag 자동 송신)
```
헤드셋은 **쓴 상태**(절전 아님)에서 컨트롤러를 깨우고 앱을 실행한다. 조작법은 `docs/MANUAL_APP_REQUIREMENTS.md`.
