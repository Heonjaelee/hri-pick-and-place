# perception/ — Phase 1–2 코드 (2026-09-16 반입 완료)

`UGRP_phase3_transfer_20260915_190720.zip`으로 Windows PC에서 반입했다.
**Linux에서 22개 테스트 전부 통과** 확인됨.

```bash
cd ~/ugrp_hri && python3 -m unittest discover -s perception/tests -v
```

## 구성

```text
synthetic/    scene_generator, labels, generate_dataset, validate_dataset, create_preview
training/     train_piece_seg, train_board_pose, common
pipeline/     board_geometry, corner_refinement, occupancy
evaluation/   evaluate_models, evaluate_models_mixed, check_thresholds
configs/      synthetic_pilot.yaml, synthetic_smoke.yaml
interaction/  models, targeting, state_machine, offline_simulator
robot/        mock_robot
supervisor/   mock_scene, supervisor_fsm
tests/        test_phase1(6) test_phase2(5) test_mock_robot(5) test_supervisor(6) = 22
```

## 반입 시 수정한 것

`interaction/init.py` → `__init__.py`, `robot/init.py` → `__init__.py`

zip 원본에서 이름이 잘못돼 있었다. Python 3의 namespace package 덕분에
테스트는 통과했지만(테스트가 `perception.robot.mock_robot` 전체 경로로 import),
`from perception.robot import MockRobot`은 실패하는 상태였다.
`robot/init.py`는 `__all__`과 re-export를 담고 있어 `__init__.py`가 분명한 의도였고,
`supervisor/__init__.py`는 정상이라 같은 규약임이 확인된다.
Phase 3 코드가 짧은 import를 쓰면 바로 터졌을 잠복 결함이다.

## 함께 반입된 것

```text
../docs/PHASE1_SYNTHETIC_YOLO_KR.md
../requirements-perception.txt
../runs/phase1/{piece,board}_pilot/weights/best.pt    (각 6 MB, 유효 torch 아카이브)
../results/phase1/pilot_evaluation_refined/metrics.json
../results/phase2/{commands,mock_robot_events,supervisor_events}.jsonl
../data/sample/scene_000000.jpg
```

## 아직 없는 것

```text
docs/PHASE2_OFFLINE_INTERACTION_KR.md    ← zip 에 없음
docs/PHASE2_SUPERVISOR_FSM_KR.md         ← zip 에 없음
```

handoff §3이 이 두 문서를 Phase 2-A/2-C 설명서로 지목한다. 코드는 다 왔지만
설계 근거 문서가 빠졌다. Windows PC에서 추가로 받아야 한다.

## 모델 추론은 아직 불가

`ultralytics` 미설치. `requirements-perception.txt`는 `numpy>=1.24`,
`opencv-python>=4.8`을 요구하는데 시스템은 numpy 1.21.5 / OpenCV 4.5.4다.

**주의:** `pip install --user ultralytics`를 그냥 실행하면 numpy가 `~/.local`에
올라가 시스템 numpy를 가린다. ROS 2의 `cv_bridge`와 `hri_camera` 노드가
시스템 numpy에 의존하므로 카메라 파이프라인이 깨질 수 있다.

권장:

```bash
python3 -m venv --system-site-packages ~/ugrp_hri/.venv
source ~/ugrp_hri/.venv/bin/activate
pip install -r ~/ugrp_hri/requirements-perception.txt
```

`--system-site-packages`로 이미 설치된 torch 2.13+cu130을 재사용하고,
numpy/opencv 갱신은 venv 안에만 가둔다. ROS 터미널에서는 venv를 activate하지 않는다.
