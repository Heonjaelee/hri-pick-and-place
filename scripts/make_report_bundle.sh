#!/usr/bin/env bash
# 보고서용 묶음 (2026-11-19). 다른 PC 로 옮길 것만 한 폴더에 모은다. 원본은 건드리지 않는다.
#   bash scripts/make_report_bundle.sh            → ~/ugrp2026/report_bundle_<날짜>/
# 원시 기록(관절·헤드셋·텔레옵 패킷)은 gzip 으로 줄여 raw/ 에 둔다.
set -euo pipefail
UGRP_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
H="$UGRP_ROOT/ugrp_hri"
OUT="$UGRP_ROOT/report_bundle_$(date +%Y%m%d)"
mkdir -p "$OUT"/{sessions,surveys,precheck,config,method,raw,code}

# 실험 블록 (시도·사진·메타·채점)
for d in "$H"/results/experiment/2026111[79]_P[1-4]_{shared,teleop}; do
    rsync -a "$d" "$OUT/sessions/"
done
rsync -a "$H/results/experiment/surveys/" "$OUT/surveys/"
for d in "$H"/results/experiment/precheck_2026111[79]_*; do rsync -a "$d" "$OUT/precheck/"; done
cp "$H/results/experiment/layout_eval_k100.csv" "$OUT/method/"
cp "$H"/results/experiment/{all_trials.csv,visual_check.csv,block_summary.csv} "$OUT/"
cp "$H/results/experiment/report_bundle_README.md" "$OUT/README.md"

# 설정 (교정·보드·카메라)
for f in board_to_robot board_spec board_plane camera_left; do cp "$H/config/$f.yaml" "$OUT/config/"; done

# 방법 (절차·배치·채점 코드)
cp "$H/experiment/README.md" "$OUT/method/experiment_README.md"
cp "$H/baseline/OPERATION.md" "$OUT/method/teleop_OPERATION.md"
cp "$H"/experiment/{scenario,score,layout_eval,runner}.py "$OUT/method/"
cp "$H"/tools/{planner,color_pieces}.py "$OUT/method/"

# 보충: 11-10 예비 시험 (교정·높이 시험·두 시스템 기록 점검) — 방법 절의 근거
mkdir -p "$OUT/supplementary"
for d in "$H"/results/experiment/{height_test_20261110,point_check_20261110_*,_pilot_20261110_*,precheck_20261110_*}; do
    rsync -a "$d" "$OUT/supplementary/"
done

# 코드 스냅샷 (실행 코드·문서·설정만 — 기록·데이터·Unity·APK 제외). 다른 PC 에서 채점을 다시 돌릴 때 쓴다.
rsync -a --prune-empty-dirs \
    --exclude 'results/' --exclude 'data/' --exclude 'runs/' --exclude 'unity/' --exclude 'workspaces/' \
    --exclude 'logs/' --exclude '__pycache__/' --exclude '*.apk' --exclude '.*/' \
    --include '*/' --include '*.py' --include '*.md' --include '*.yaml' --include '*.yml' --include '*.sh' \
    --include '*.txt' --include '*.cs' --exclude '*' \
    "$H/" "$OUT/code/ugrp_hri/"

# 구현: 헤드셋 앱 (우리 시스템 Hri_Quest — 우리가 쓴 스크립트·씬·설정 + 실험에 설치한 APK. Oculus·Interaction SDK 는 빼고)
Q="$UGRP_ROOT/Hri_Quest"
mkdir -p "$OUT/implementation/quest_app_Hri_Quest"/{Assets,Packages,Build}
rsync -a --exclude '*.meta' "$Q/Assets/Scripts" "$Q/Assets/Scenes" "$OUT/implementation/quest_app_Hri_Quest/Assets/"
rsync -a "$Q/ProjectSettings" "$OUT/implementation/quest_app_Hri_Quest/"
cp "$Q"/Packages/*.json "$OUT/implementation/quest_app_Hri_Quest/Packages/"
cp "$Q/Build/hri_261110_1534_ugrpkey.apk" "$OUT/implementation/quest_app_Hri_Quest/Build/"
# 텔레옵 앱 — 소스는 이 PC 에 없다 (요구사항 문서로 따로 만든 앱). 실험에 쓴 v0.5 APK 는 헤드셋에서 꺼내 둔 경우만
mkdir -p "$OUT/implementation/teleop_app"
cp "$H/baseline/docs/MANUAL_APP_REQUIREMENTS.md" "$OUT/implementation/teleop_app/"
cp "$H/baseline/app/v0.4.apk" "$OUT/implementation/teleop_app/"   # 실험은 v0.5 (같은 controller_input 형식)
# 예전 ROS 구현 (source/) 과 작업 문서
rsync -a "$UGRP_ROOT/source/" "$OUT/implementation/ros_pipeline_legacy/"
mkdir -p "$OUT/docs"
cp "$UGRP_ROOT"/{10월_작업_보고서.md,HANDOFF_FOR_CLAUDE_2026-10-22.md,UGRP_HRI_PROJECT_HANDOFF_2026-09-15.md} "$OUT/docs/"
cp "$UGRP_ROOT/작업 진행 상황 메모" "$OUT/docs/작업_진행_상황_메모.txt"

# 원시 기록 (빈 파일 제외)
for f in "$H"/results/experiment/joints_2026111[79]_*.jsonl "$H"/results/quest_packets_2026111[79]_*.jsonl \
         "$H"/baseline/logs/baseline_packets_2026111[79]_*.jsonl "$H/results/interaction_log.jsonl"; do
    [ -s "$f" ] || continue
    gzip -c "$f" > "$OUT/raw/$(basename "$f").gz"
done

du -sh "$OUT" "$OUT"/*
echo "파일 수: $(find "$OUT" -type f | wc -l)"
# 한 파일로 (다른 PC 로 옮길 것)
(cd "$(dirname "$OUT")" && rm -f "$(basename "$OUT").zip" && zip -qr "$(basename "$OUT").zip" "$(basename "$OUT")" -x "*/.venv/*")
ls -la "$OUT.zip"
