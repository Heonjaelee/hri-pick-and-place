#!/usr/bin/env bash
# 실험 기록 백업 (2026-11-10). 하루가 끝날 때, 또는 블록마다 실행한다.
#   bash scripts/backup_results.sh
# ~/ugrp2026/backup/results_<날짜>/ 에 복사한다. 지우지 않고 덮어쓰기만 하므로 여러 번 돌려도 된다.
# 같은 디스크 안의 복사본이라 디스크 고장에는 못 버틴다 — 실험이 끝나면 외장 드라이브에도 한 번 복사할 것.
# 휴대폰 영상은 직접 ~/ugrp2026/backup/videos/<날짜>/ 에 넣는다.
set -euo pipefail
HRI="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEST="$(cd "$HRI/.." && pwd)/backup/results_$(date +%Y%m%d)"
mkdir -p "$DEST/results" "$DEST/baseline_logs"

cd "$HRI/results"
rsync -a --exclude '_dryrun*' experiment "$DEST/results/"
rsync -a workspace "$DEST/results/" 2>/dev/null || true
rsync -a interaction_log.jsonl quest_packets_*.jsonl "$DEST/results/" 2>/dev/null || true
rsync -a "$HRI/baseline/logs/" "$DEST/baseline_logs/"

echo "백업: $DEST"
du -sh "$DEST"
# 원본과 개수 비교 — 다르면 복사가 덜 된 것
src_n=$(find experiment -path '*_dryrun*' -prune -o -type f -print | wc -l)
dst_n=$(find "$DEST/results/experiment" -type f | wc -l)
echo "experiment 파일 수: 원본 $src_n / 백업 $dst_n"
