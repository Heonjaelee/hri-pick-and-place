"""
말에 가려져도 되는 보드 코너 보정.

YOLO 코너를 초기값으로 받아, 가려지지 않은 검은 칸들의 중심을 모아
보드 호모그래피를 다시 맞춘다.

기존 perception/pipeline/corner_refinement.py 는 OpenCV 7x7 내부 코너가
전부 보여야 동작한다. 말이 하나라도 교차점을 가리면 실패하고 YOLO 값을
그대로 쓴다. 실제 작업 중에는 항상 말이 올라가 있으므로 사실상 늘 실패한다.
이 방식은 32개 검은 칸 중 일부만 보여도 된다.
"""
from __future__ import annotations

import cv2
import numpy as np

BOARD = np.float32([[0, 0], [8, 0], [8, 8], [0, 8]])


def refine_by_squares(image: np.ndarray, corners: np.ndarray, iters: int = 3,
                      min_squares: int = 8, max_shift_cells: float = 1.0):
    """max_shift_cells: 출발 코너에서 이만큼(칸 단위) 넘게 움직인 결과는 믿지 않는다.
    추적 중(직전 결과에서 출발)이면 작게, YOLO 값에서 출발하면 크게 준다."""
    """(refined_corners | None, 사용한 칸 수)"""
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
    corners = np.float32(corners)
    if corners.shape != (4, 2):
        return None, 0
    H_b2i = cv2.getPerspectiveTransform(BOARD, corners)
    sq = np.mean([np.linalg.norm(corners[1] - corners[0]),
                  np.linalg.norm(corners[3] - corners[0])]) / 8
    if sq < 6:
        return None, 0
    h, w = gray.shape[:2]
    x0, y0 = np.floor(corners.min(0) - sq).astype(int).clip(0)
    x1, y1 = np.ceil(corners.max(0) + sq).astype(int)
    x1, y1 = min(x1, w), min(y1, h)
    roi = gray[y0:y1, x0:x1]
    if roi.size == 0:
        return None, 0
    _, dark = cv2.threshold(roi, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    k = max(3, int(sq * 0.12)) | 1
    dark = cv2.erode(dark, np.ones((k, k), np.uint8))
    n, _, stats, cent = cv2.connectedComponentsWithStats(dark)
    lo, hi = (sq * 0.45) ** 2, (sq * 1.1) ** 2
    cands = [cent[i] + (x0, y0) for i in range(1, n)
             if lo <= stats[i, 4] <= hi and 0.5 <= stats[i, 2] / max(stats[i, 3], 1) <= 2.0]
    if len(cands) < min_squares:
        return None, len(cands)
    cands = np.float32(cands)

    used = 0
    ok_fit = False
    # 넓은 허용치로 먼저 붙잡고 점점 좁힌다 (초기값이 반 칸 가까이 틀려도 수렴)
    tolerances = [0.45, 0.35, 0.25] + [0.2] * max(0, iters - 3)
    for tol in tolerances[:max(iters, 3)]:
        b = cv2.perspectiveTransform(cands.reshape(1, -1, 2), np.linalg.inv(H_b2i))[0]
        idx = np.round(b - 0.5)
        keep = (np.abs(b - 0.5 - idx).max(1) < tol) & (idx >= 0).all(1) & (idx <= 7).all(1)
        # 검은 칸만 남긴다 (색 규칙은 초기 추정에서 다수결로 정함)
        if keep.sum() >= min_squares:
            parity = ((idx[keep, 0] + idx[keep, 1]) % 2).astype(int)
            major = int(np.bincount(parity, minlength=2).argmax())
            keep &= ((idx[:, 0] + idx[:, 1]) % 2).astype(int) == major
        if keep.sum() < min_squares:
            break
        H_new, inl = cv2.findHomography(idx[keep] + 0.5, cands[keep], cv2.RANSAC, sq * 0.2)
        if H_new is None:
            break
        H_b2i, used, ok_fit = H_new, int(inl.sum()), True
    if not ok_fit or used < min_squares:
        return None, used
    refined = cv2.perspectiveTransform(BOARD.reshape(1, -1, 2), H_b2i)[0]
    # 출발값에서 너무 멀면 다른 격자에 붙은 것이다
    if np.linalg.norm(refined - corners, axis=1).max() > sq * max_shift_cells:
        return None, used
    return refined.astype(np.float32), used


def _orderings(q: np.ndarray):
    """정사각형 격자의 네 모서리 순서 8가지(회전 4 × 뒤집기 2)."""
    idx = [0, 1, 2, 3]
    for r in range(4):
        rot = idx[r:] + idx[:r]
        yield q[rot]
        yield q[[rot[0], rot[3], rot[2], rot[1]]]


def init_from_chessboard(image: np.ndarray, yolo_corners: np.ndarray):
    """보드 위에 말이 없을 때 OpenCV 7x7 내부 코너로 정확히 잡는다.

    YOLO 코너가 한 칸 넘게 틀려도 된다 (검색 영역만 YOLO로 정한다).
    반환: (outer_corners | None)
    """
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
    y = np.float32(yolo_corners)
    sq = np.mean([np.linalg.norm(y[1] - y[0]), np.linalg.norm(y[3] - y[0])]) / 8
    h, w = gray.shape[:2]
    x0, y0 = np.floor(y.min(0) - 1.5 * sq).astype(int).clip(0)
    x1, y1 = np.ceil(y.max(0) + 1.5 * sq).astype(int)
    x1, y1 = min(x1, w), min(y1, h)
    roi = gray[y0:y1, x0:x1]
    if roi.size == 0:
        return None
    roi = cv2.createCLAHE(3.0, (8, 8)).apply(roi)
    ok, inner = cv2.findChessboardCornersSB(
        roi, (7, 7), cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
    if not ok:
        return None
    inner = inner.reshape(-1, 2) + (x0, y0)
    grid = np.float32([[c + 1, r + 1] for r in range(7) for c in range(7)])
    H, _ = cv2.findHomography(grid, inner.astype(np.float32))
    if H is None:
        return None
    outer = cv2.perspectiveTransform(BOARD.reshape(1, -1, 2), H)[0]
    # 칸 이름(a1 등)의 방향은 YOLO 순서를 따른다
    best = min(_orderings(outer), key=lambda o: float(np.linalg.norm(o - y, axis=1).sum()))
    # 엉뚱한 체커보드를 잡지 않았는지: 중심이 YOLO 사각형 근처여야 한다
    if np.linalg.norm(best.mean(0) - y.mean(0)) > 2.5 * sq:
        return None
    return best.astype(np.float32)


class BoardTracker:
    """고정 카메라·고정 보드 전제: 한 번 맞춘 코너를 다음 프레임의 출발점으로 쓴다.

    YOLO 코너는 프레임마다 수~수십 px 흔들린다. 매번 YOLO 값에서 출발하면
    흔들림이 큰 프레임에서 보정이 실패한다. 직전 보정 결과에서 출발하면
    보드가 움직이지 않는 한 계속 붙어 있는다. 직전 결과로 실패하면 YOLO 값으로
    다시 시도하고, 그래도 실패하면 잠금을 푼다.
    """

    def __init__(self, max_misses: int = 5, chessboard_interval: float = 0.5) -> None:
        self.locked: np.ndarray | None = None
        self.misses = 0
        self.max_misses = max_misses
        self.last_used = 0
        self.chessboard_interval = chessboard_interval
        self._last_chessboard_try = -1e9
        self.source = ""          # 마지막 잠금이 어디서 왔는지 (track / chessboard / yolo)

    def update(self, image: np.ndarray, yolo_corners: np.ndarray | None, now: float | None = None):
        import time as _time
        now = _time.monotonic() if now is None else now
        tried = []
        if self.locked is not None:
            tried.append(("track", self.locked))
        elif yolo_corners is not None and now - self._last_chessboard_try >= self.chessboard_interval:
            # 잠금이 없을 때: 빈 보드면 OpenCV 체커보드 검출이 가장 정확하다
            self._last_chessboard_try = now
            cb = init_from_chessboard(image, yolo_corners)
            if cb is not None:
                tried.append(("chessboard", cb))
        if yolo_corners is not None:
            q = np.float32(yolo_corners)
            tried.append(("yolo", q))
            # YOLO 사각형이 보드보다 크거나 작게 나오는 일이 잦다.
            # 중심 기준으로 배율을 바꿔가며 격자를 다시 붙여본다.
            centre = q.mean(axis=0)
            for f in (0.94, 0.88, 0.82, 1.06):
                tried.append((f"yolo x{f:.2f}", centre + (q - centre) * f))
        for source, start in tried:
            limit = 0.75 if source == "track" else (1.0 if source == "chessboard" else 2.5)
            refined, used = refine_by_squares(image, start, max_shift_cells=limit)
            self.last_used = used
            if refined is not None:
                self.locked = refined
                self.misses = 0
                self.source = source
                return refined, used, True
            if source == "chessboard":
                # 칸 기반 재적합이 실패해도 체커보드 결과 자체는 정확하다
                self.locked = start
                self.misses = 0
                self.source = source
                return start, used, True
        self.misses += 1
        if self.misses > self.max_misses:
            self.locked = None
        return self.locked, self.last_used, False
