# 평가 실험 당일 절차 (2026-11-10 작성)

우리 시스템(머리·손 방향 + 제스처, `shared`)과 텔레옵(컨트롤러 수동 조작, `teleop`)을 같은 과제로 비교한다.
모든 명령은 `cd ~/ugrp2026/ugrp_hri && source scripts/piper_env.sh` 한 뒤 실행한다.
**판정은 실험 중에 하지 않는다.** 원시값만 남기고 채점(`experiment.score`)에서 기준을 적용한다.

## ★ 48 mm 말이 오면 (참가자 전에, 약 30분) — 11-10 에 못 한 것
1. 장비 켜기(1절) → 교정 점검 `python -m experiment.precheck` (5 mm 이하)
2. 높이 변경 시험 2 — 이웃 위로 넘기 (로봇 좌표, 카메라 불필요):
   `python tools/plan_trial.py present --at 250,0` → 그 아래 이웃 말, `present --at 250,-65` → 그 아래 옮길 말,
   `python tools/plan_trial.py run --reps 1 --src 250,-65 --dst 250,65 --neighbors "250,0"` → 이웃이 안 밀렸는지 본다
3. 뷰어에 말 하나만 두고 개수가 1 로 나오는지 (66 mm 말은 둘로 쪼개졌다)
4. shared 로 이웃 있는 배치 한두 개 (예: 참가자 T0, 세션 `_pilot_...`, N1·O2) — 이웃 이동이 3 mm 안
하나라도 안 되면 실험 전에 원인부터.

## 0. 실험 전날까지
- [ ] 보드 네 모서리 테이프 고정, 카메라 위치 고정 (높이 636 mm — 바뀌면 `config/board_spec.yaml`)
- [ ] 말 4개 (갈색 같은 종류), 예비 1개
- [ ] 참가자 4명 일정, NASA-TLX 종이 양식 (8장 = 4명 × 2블록), 사후 면담 질문
- [ ] 휴대폰 삼각대 (보드·팔·참가자 손이 함께 보이게), 휴대폰 저장 공간·충전
- [ ] 48 mm 말로 높이 변경 실기 시험 2 다시 (11-10: 66 mm 말로 하다 충돌 — 계획기는 48 mm 기준), 예비 시험
      (11-10 완료: 시험 1, 텔레옵 Y 정지, 두 시스템 기록·채점 점검)
- [ ] **말은 48 mm 만** — 계획기·잡는 깊이·교정 측정이 모두 48 mm 기준. 66 mm 말은 이웃 위를 넘을 때 부딪힌다

## 1. 장비 켜기 (매일)
1. 팔 전원 → 비상정지 해제 → CAN (sudo, 직접):
   `sudo ip link set can0 down; sudo ip link set can0 type can bitrate 1000000 && sudo ip link set can0 up`
   → `candump can0` 에 프레임이 계속 찍혀야 한다.
2. 터미널 A — 드라이버: `bash scripts/run_driver.sh`
3. 터미널 B — 관절 기록기 (하루 종일 켜 둔다): `python -m experiment.joint_logger`
4. 헤드셋 USB 연결, `adb devices` 에 `device`.
5. **교정 점검** — 뷰어를 관찰 모드로 켜고(아래 2-1, `--execute` 없이), 보드에 말 하나만 둔 채:
   `python -m experiment.precheck` (★ 팔이 움직인다)
   놓인 위치 오차가 5 mm 를 넘으면 실험하지 말고 재교정 (`tools/place_calib.py`).

## 2. 블록 진행 (참가자 1명 × 시스템 1개)
참가자 순서: P1·P3 은 shared 먼저, P2·P4 는 teleop 먼저.

### 2-1. 서버 켜기 (터미널 C) — 한 번에 하나만 (카메라·포트 8765/8766 을 같이 쓴다)
- shared: `python -u tools/stream_view.py --board-mm 269 --piece-height 48 --quest --quest-legacy --input --execute --plan`
- teleop: `bash baseline/server/run_teleop.sh --execute`

### 2-2. 헤드셋 앱
- shared: `adb shell monkey -p com.DefaultCompany.Hri_Quest -c android.intent.category.LAUNCHER 1`
- teleop: 양쪽 컨트롤러를 먼저 깨운 뒤 `adb shell monkey -p kr.ac.dgist.piper.manualbaseline -c android.intent.category.LAUNCHER 1`
- 앱을 바꿀 때는 이전 앱을 끈다: `adb shell am force-stop <패키지>`
- 화면이 정면에 없으면 Meta 버튼 길게.
- 텔레옵 연습 전 안내: **오른쪽 그립을 쥔 채** 왼쪽 X 두 번 → 시작 자세 (그립 없이 X 만 누르면 안 움직인다 — 11-10 예비에서 헷갈림).
  이동은 그립을 쥔 동안만: 오른쪽 스틱 앞뒤·좌우, 트리거+스틱 = 위아래, A 잡기, B 놓기, 왼쪽 스틱 = 회전, Y = 정지. 전체는 `baseline/OPERATION.md`.

### 2-3. 진행 화면 (터미널 D)
`python -m experiment.runner --participant P1 --system shared`
블록 시작: 휴대폰 녹화를 켜고 **이 화면을 1초 이상 찍은 뒤** Enter → 화면에 세션 이름·시각이 크게 나온다 → 휴대폰을 실험 장면으로 돌린다.
시도마다:
1. 화면에 나온 배치대로 말을 칸 중앙에 놓고 Enter → 전 사진·배치 확인 (경고가 나오면 고쳐 놓고 다시)
2. **"N번 시작"** 이라고 소리 내 말하면서 `s` (영상 소리로 시도마다 시각을 맞춘다) — 헤드셋에 출발 물체(초록 원)·도착 칸(노란 테두리)이 나타난다
3. 끝나면 `e` (말을 놓고 그리퍼가 말 위로 벗어난 순간). 실패면 `f` → 코드
   텔레옵이면 다음에 "그립을 놓았으면 Enter" — 참가자가 그립을 놓은 걸 보고 Enter → 팔이 수직으로 올라 영점으로 (시도 시간에 안 들어감)
   1 시간초과 2 떨어뜨림 3 비상정지 4 출발 잘못 5 목적지 잘못 6 제스처 7 계획 거부 8 집기 실패 9 충돌 0 기타
4. 팔이 물러나면 Enter → 후 사진 (놓인 위치·이웃 이동이 화면에 나온다, 판정 아님)
중간에 끊기면 `--resume <번호>` 로 이어서.

시도 구성: 연습 3 → 비교 12 배치 × 1회 (무작위) → 범위 2 (R1·R2, 우리 계획기는 거부 예상). 블록당 17 시도.
말은 칸 중앙에서 **5 mm 안**에 놓는다 (넘으면 경고 — 이웃 있는 배치는 10 mm 어긋나면 계획 성공률이 61~91 % 로 떨어진다).
제한 시간 초안 3분 — 넘으면 실패 코드 1.

### 2-4. 블록 끝
진행 화면이 영상 파일 이름을 물으면 휴대폰 녹화를 끄고 이름을 적는다 (모르면 Enter).
NASA-TLX (종이) → 서버 끄기 (Ctrl+C) → 앱 끄기 → `bash scripts/backup_results.sh` → 다음 블록.
마지막 블록 뒤 사후 면담 (선호 시스템과 이유).

## 3. 안전
- shared 비상 정지: 뷰어 창에서 `x`, 복구 `h`. teleop: 왼쪽 Y (누르는 동안 정지) 또는 그립을 놓는다.
- 실험자 한 명은 항상 PC 앞에. 팔이 예상과 다르게 움직이면 바로 멈춘다.
- 시스템을 바꿀 때 팔이 영점(접힌 자세)인지 확인.

## 4. 끝내기 (매일)
진행 화면·서버 종료 → `bash scripts/backup_results.sh` → 휴대폰 영상을 `~/ugrp2026/backup/videos/<날짜>/` 로 복사 → 앱 끄기 → 관절 기록기 Ctrl+C → 드라이버 종료 → 팔 끄기(아래) → CAN down (sudo) → 팔 전원.
```python
# /usr/bin/python3, PYTHONPATH=~/ugrp2026/pydeps/driver
from piper_sdk import C_PiperInterface_V2; import time
p = C_PiperInterface_V2("can0"); p.ConnectPort(); time.sleep(0.5)
for _ in range(20):
    p.DisableArm(7); time.sleep(0.1)
    if not any(p.GetArmEnableStatus()): break
```

## 5. 채점
`python -m experiment.score results/experiment/<세션> [...]` → `<세션>/score_trials.csv`
기준은 인자로: `--neighbor-mm 3 --time-limit 180 --near 0.10`.

## 6. 기록이 남는 곳
| 기록 | 위치 |
|---|---|
| 시도·전후 사진·배치 확인 | `results/experiment/<날짜>_<참가자>_<시스템>/` |
| 관절·말단·그리퍼 | `results/experiment/joints_<시각>.jsonl` |
| 우리 시스템 상태·선택·제스처·로봇 단계 | `results/interaction_log.jsonl` |
| 우리 시스템 헤드셋 원본 패킷 (손 관절 포함) | `results/quest_packets_<시각>.jsonl` |
| 작업환경 스냅샷 | `results/workspace/` |
| 텔레옵 컨트롤러 입력 | `baseline/logs/baseline_packets_<시각>.jsonl` (헤드셋 시계 — 진행 화면이 시계 차를 meta.json 에 남긴다) |
| 교정 점검 | `results/experiment/precheck_<시각>/` |
| 휴대폰 영상 시각 맞춤·파일 이름 | 블록 폴더 `meta.json` 의 `video` |
| 설문 (종이 → 나중에 입력) | `results/experiment/surveys/` (participants, nasa_tlx, post_interview .csv) |
| 백업 | `~/ugrp2026/backup/results_<날짜>/`, 영상 `~/ugrp2026/backup/videos/<날짜>/` (같은 디스크 — 끝나면 외장에도) |

## 7. 문제 해결
- 카메라 프레임 없음 (`select() timeout`): 카메라 USB 를 뺐다 꽂는다.
- 헤드셋 영상 멈춤: 서버가 켜져 있는지, `adb reverse --list` 에 8765/8766 이 있는지. 없으면 USB 재연결 후 `adb reverse tcp:8765 tcp:8765 && adb reverse tcp:8766 tcp:8766`.
- 드라이버를 다시 띄웠으면 서버도 다시 띄운다 (enable 이 풀린다).
- 사진이 안 찍힘: 서버가 카메라를 잡고 있어야 한다 (진행 화면만으로는 못 찍는다).
- 서버를 바꿀 때 이전 서버가 정말 꺼졌는지: `fuser /dev/video0` 가 비어 있어야 한다. 남아 있으면 `/dev/video0 를 열 수 없다`.
- 뷰어(shared 서버)를 다시 띄우면 Hri_Quest 앱은 스스로 다시 붙지 않는다 (켜질 때만 연결) → 앱도 다시 시작:
  `adb shell am force-stop com.DefaultCompany.Hri_Quest && adb shell monkey -p com.DefaultCompany.Hri_Quest -c android.intent.category.LAUNCHER 1`
