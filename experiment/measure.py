"""사진 한 장 → 보드 격자 + 말 위치(보드 mm·영상 px) + 원시 형상값. 진행 화면과 채점이 같이 쓴다.

판정은 하지 않는다 (서 있음·이동 기준은 채점 단계에서). 위치는 높이 48 mm 고정으로,
서 있음 판정용 원시값(자동 추정 높이·지름·넓이·외곽 비율)은 따로 남긴다.
입력 사진은 서버가 저장한 왜곡 보정·감마 적용 전체 해상도 영상이다.
"""
from __future__ import annotations

import pathlib
import sys

import cv2
import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

BOARD_MM = 269.0
PIECE_H = 48.0
_MODEL = None
_K = None


def _model():
    global _MODEL
    if _MODEL is None:
        from ultralytics import YOLO
        _MODEL = YOLO(str(ROOT / "runs/phase1/board_pilot/weights/best.pt"))
    return _MODEL


def _k():
    global _K
    if _K is None:
        from undistort import Undistorter
        _K = Undistorter.from_config().K
    return _K


def find_board(img):
    """place_calib.find_board_in 과 같은 방식 (모델을 한 번만 읽는다). (quad, 맞춘 칸 수) 또는 (None, 0)."""
    from board_refit import BoardTracker
    det = _model().predict(img, imgsz=1280, conf=0.25, verbose=False)[0]
    if det.keypoints is None or len(det.boxes) == 0:
        return None, 0
    best = int(np.argmax(det.boxes.conf.cpu().numpy()))
    k = np.float32(det.keypoints.xy.cpu().numpy()[best][:4])
    quad, used, _ = BoardTracker().update(img, k)
    return quad, int(used)


def analyze(img_or_path, camera_height_mm: float = 636.0) -> dict:
    import color_pieces
    from workspace import pieces_board_mm, square_of
    img = cv2.imread(str(img_or_path)) if not isinstance(img_or_path, np.ndarray) else img_or_path
    if img is None:
        return {"ok": False, "why": "사진 없음"}
    quad, used = find_board(img)
    if quad is None:
        return {"ok": False, "why": "보드 격자 못 찾음"}
    fixed, _, _ = color_pieces.detect(img, quad, K=_k(), camera_height_mm=camera_height_mm,
                                      board_mm=BOARD_MM, piece_height_mm=PIECE_H)
    auto, _, _ = color_pieces.detect(img, quad, K=_k(), camera_height_mm=camera_height_mm,
                                     board_mm=BOARD_MM, piece_height_mm=None)
    bm = pieces_board_mm([p.center_px for p in fixed], quad, BOARD_MM)
    pieces = []
    for p, b in zip(fixed, bm):
        # 같은 덩어리의 자동 높이 추정값 (실루엣 중심이 가장 가까운 것)
        a = min(auto, key=lambda q: np.hypot(*np.subtract(q.silhouette_center_px, p.silhouette_center_px)),
                default=None)
        x, y, w, h = cv2.boundingRect(np.int32(p.polygon_px))
        pieces.append({
            "board_mm": [round(b[0], 2), round(b[1], 2)], "square": square_of(b, BOARD_MM),
            "base_px": [round(v, 1) for v in p.center_px],
            "silhouette_px": [round(v, 1) for v in p.silhouette_center_px],
            "radius_px": round(float(np.sqrt(p.area_cells) * (np.linalg.norm(quad[1] - quad[0]) / 8) / 2), 1),
            "area_cells": round(p.area_cells, 3), "bbox_px": [x, y, w, h],
            "est_height_mm": None if a is None or a.est_height_mm is None else round(a.est_height_mm, 1),
            "est_diameter_mm": None if p.est_diameter_mm is None else round(p.est_diameter_mm, 1),
        })
    return {"ok": True, "quad_px": np.round(np.float32(quad), 1).tolist(), "refit_cells": used,
            "camera_height_mm": camera_height_mm, "pieces": pieces}


def cell_polygon_px(quad, square: str) -> list[list[float]]:
    """칸 네 모서리의 영상 좌표 (도착 칸 표시용)."""
    c, r = "abcdefgh".index(square[0]), int(square[1]) - 1
    M = cv2.getPerspectiveTransform(np.float32([[0, 0], [8, 0], [8, 8], [0, 8]]), np.float32(quad))
    pts = np.float32([[c, r], [c + 1, r], [c + 1, r + 1], [c, r + 1]]).reshape(1, -1, 2)
    return np.round(cv2.perspectiveTransform(pts, M)[0], 1).tolist()
