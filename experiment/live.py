"""실험 중 영상 서버가 매 프레임 부르는 부분 — 목표 표시와 사진 요청 처리 (2026-11-10).

두 서버(뷰어 stream_view, 텔레옵 baseline_server 의 카메라 tools/video_stream.CameraSource)가
같은 코드로 같은 표시를 그리게 하려고 한곳에 둔다. 진행 화면(experiment.runner)과는 파일로 주고받는다:
    results/experiment/current_trial.json  진행 중인 시도와 표시 좌표 (runner 가 씀)
    results/experiment/snap_request.json   사진 요청 {"path": 저장 경로, ...} (runner 가 쓰고 서버가 지움)
좌표는 왜곡 보정한 전체 해상도 영상 기준 px. 표시는 state 가 "running" 일 때만 그린다.
"""
from __future__ import annotations

import json
import os
import pathlib
import time

import cv2
import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
EXP_DIR = ROOT / "results/experiment"
CURRENT = EXP_DIR / "current_trial.json"
SNAP_REQUEST = EXP_DIR / "snap_request.json"

SRC_COLOR = (0, 255, 0)        # 출발 물체: 초록 원
DST_COLOR = (0, 220, 255)      # 도착 칸: 노랑 테두리


class Live:
    def __init__(self, source: str) -> None:
        self.source = source            # "viewer" | "teleop"
        self._cur: dict | None = None
        self._mtime = 0.0
        self._next_poll = 0.0

    def _poll(self) -> None:
        now = time.monotonic()
        if now < self._next_poll:
            return
        self._next_poll = now + 0.1
        try:
            m = CURRENT.stat().st_mtime
        except FileNotFoundError:
            self._cur, self._mtime = None, 0.0
            return
        if m != self._mtime:
            try:
                self._cur = json.loads(CURRENT.read_text(encoding="utf-8"))
                self._mtime = m
            except (ValueError, OSError):
                pass                    # 쓰는 중이면 다음에 다시 읽는다

    def handle_snapshot(self, image: np.ndarray) -> str | None:
        """사진 요청이 있으면 표시를 그리기 전 영상을 그대로 저장한다."""
        if not SNAP_REQUEST.exists():
            return None
        try:
            req = json.loads(SNAP_REQUEST.read_text(encoding="utf-8"))
            path = pathlib.Path(req["path"])
        except (ValueError, OSError, KeyError):
            return None
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = path.with_suffix(".tmp.png")
        cv2.imwrite(str(tmp), image)
        os.replace(tmp, path)
        path.with_suffix(".json").write_text(json.dumps(
            {"t": time.time(), "source": self.source, "shape": list(image.shape), **req},
            ensure_ascii=False), encoding="utf-8")
        SNAP_REQUEST.unlink(missing_ok=True)
        return str(path)

    def draw(self, image: np.ndarray, scale: float = 1.0) -> np.ndarray:
        """state 가 running 이면 출발 물체와 도착 칸을 그린 사본을 돌려준다. 아니면 그대로."""
        self._poll()
        cur = self._cur
        if not cur or cur.get("state") != "running" or not cur.get("overlay"):
            return image
        ov = cur["overlay"]
        out = image.copy()
        k = 1.0 / max(scale, 1e-3)
        thick = max(3, int(round(3 * k)))
        if ov.get("dst_poly_px"):
            cv2.polylines(out, [np.int32(ov["dst_poly_px"])], True, DST_COLOR, thick, cv2.LINE_AA)
        if ov.get("src_px"):
            cv2.circle(out, tuple(int(v) for v in ov["src_px"]), int(ov.get("src_r_px", 30)),
                       SRC_COLOR, thick, cv2.LINE_AA)
        return out

    @property
    def trial(self) -> dict | None:
        self._poll()
        return self._cur
