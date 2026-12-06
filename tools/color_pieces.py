"""
보드 위 물체를 색으로 찾는다. 물체 색을 미리 정하지 않고 화면에서 스스로 배운다.

원리: 보드를 정면화하면 각 칸은 검은색 아니면 흰색이어야 한다.
     그 예상 색에서 크게 벗어나는 픽셀이 곧 물체다.
     칸 밝기는 64칸의 중앙값으로 추정하므로 절반 이하가 가려져도 견딘다.
     칸 색(a,b)은 칸 가장자리 띠에 맞춘 곡면이라 보드 한쪽만 물든 조명도 견딘다.

YOLO 학습 라벨(물체 mask + 보드 4코너)도 같은 결과로 자동 생성한다.
"""
from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

BOARD_UNITS = np.float32([[0, 0], [8, 0], [8, 8], [0, 8]])
FILES = "abcdefgh"


@dataclass
class ColorPiece:
    center_px: tuple[float, float]       # ★ 바닥이 보드에 닿은 지점 (칸 판정·로봇 좌표에 쓴다)
    polygon_px: np.ndarray               # (N,2) 원본 영상 좌표 (실루엣 전체)
    square: str
    area_cells: float                    # 칸 넓이 대비
    cell_cover: float                    # 그 칸을 덮은 비율
    silhouette_center_px: tuple[float, float] | None = None   # 보정 전 중심
    lean_px: float = 0.0                 # 윗면이 바깥으로 밀린 정도
    est_height_mm: float | None = None   # 밀린 정도로 역산한 물체 높이 (자동)
    est_diameter_mm: float | None = None # 실루엣 폭에서 역산한 지름 (그리퍼 폭 참고용)
    radius_px: float = 0.0               # 수직 소실점까지 거리 (추정 신뢰도 지표)


def rectify(image: np.ndarray, quad, size: int = 560):
    dst = np.float32([[0, 0], [size, 0], [size, size], [0, size]])
    H = cv2.getPerspectiveTransform(np.float32(quad), dst)
    return cv2.warpPerspective(image, H, (size, size)), H


def vertical_vanishing_point(quad, K, board_mm: float = 280.0):
    """보드 평면의 법선 방향이 영상에서 모이는 점.

    물체는 높이가 있을수록 이 점에서 멀어지는 쪽으로 기울어 보인다.
    카메라가 보드를 정확히 수직으로 보지 않아도 맞는다.
    """
    K = np.asarray(K, float)
    cell = board_mm / 8.0
    obj = np.float32([[0, 0], [8 * cell, 0], [8 * cell, 8 * cell], [0, 8 * cell]])
    Hb = cv2.getPerspectiveTransform(obj, np.float32(quad))      # 보드 mm → 영상
    M = np.linalg.inv(K) @ Hb
    r1, r2 = M[:, 0], M[:, 1]
    scale = (np.linalg.norm(r1) + np.linalg.norm(r2)) / 2
    r1, r2 = r1 / np.linalg.norm(r1), r2 / np.linalg.norm(r2)
    r3 = np.cross(r1, r2)
    v = K @ r3
    if abs(v[2]) < 1e-9:
        return None, scale
    return (float(v[0] / v[2]), float(v[1] / v[2])), scale


def base_point(polygon, vp, height_ref_mm: float | None = None):
    """실루엣에서 바닥 접점(중심)을 추정한다.

    소실점 vp 를 향하는 방향이 '아래', 반대가 '위'다.
    실루엣을 그 축에 투영하면 [바닥 끝 … 윗면 끝] 이 되고,
    바닥 원의 지름은 축에 수직인 폭과 같다고 보면 바닥 중심이 나온다.
    """
    pts = np.asarray(polygon, np.float32).reshape(-1, 2)
    c = pts.mean(axis=0)
    u = c - np.asarray(vp, np.float32)          # 소실점에서 멀어지는 방향 = 위
    n = np.linalg.norm(u)
    if n < 1e-6:
        return tuple(map(float, c)), 0.0, None
    u = u / n
    perp = np.array([-u[1], u[0]], np.float32)
    along = (pts - c) @ u
    across = (pts - c) @ perp
    width = float(across.max() - across.min())      # 물체 지름 (축에 수직)
    low = float(along.min())                        # 바닥 쪽 끝
    lean = float((along.max() - along.min()) - width)   # 지름을 넘는 길이 = 기울어 밀린 양
    base = c + u * (low + width / 2.0)
    return tuple(map(float, base)), max(0.0, lean), None
    dst = np.float32([[0, 0], [size, 0], [size, size], [0, size]])
    H = cv2.getPerspectiveTransform(np.float32(quad), dst)
    return cv2.warpPerspective(image, H, (size, size)), H


def square_colors(warp_lab: np.ndarray, size: int = 560):
    """짝/홀 칸의 대표 색 (칸 중앙부의 중앙값 → 64칸 중앙값)."""
    cell = size // 8
    groups = {0: [], 1: []}
    for r in range(8):
        for c in range(8):
            m = int(cell * 0.25)
            patch = warp_lab[r * cell + m:(r + 1) * cell - m, c * cell + m:(c + 1) * cell - m]
            groups[(r + c) % 2].append(np.median(patch.reshape(-1, 3), axis=0))
    return {k: np.median(np.array(v), axis=0) for k, v in groups.items()}


def ring_colors(warp_lab: np.ndarray, size: int = 560, inner: float = 0.06, outer: float = 0.16):
    """칸마다 가장자리 띠의 중앙값 (8,8,3).

    말은 칸 가운데에 서므로 띠는 칸이 차 있어도 대개 바닥색이다.
    맨 가장자리(inner)는 격자가 몇 px 어긋나면 옆 칸 색이 섞여 뺀다.
    """
    cell = size // 8
    a, b = int(round(cell * inner)), int(round(cell * outer))
    yy, xx = np.mgrid[0:cell, 0:cell]
    edge = np.minimum.reduce([yy, xx, cell - 1 - yy, cell - 1 - xx])
    ring = (edge >= a) & (edge < b)
    out = np.zeros((8, 8, 3), np.float32)
    for r in range(8):
        for c in range(8):
            out[r, c] = np.median(warp_lab[r * cell:(r + 1) * cell, c * cell:(c + 1) * cell][ring], axis=0)
    return out


def _quad_terms(x, y):
    return np.stack([np.ones_like(x), x, y, x * x, x * y, y * y], -1)


def color_surface(ring: np.ndarray, parity: int, iters: int = 4, floor: float = 3.0):
    """같은 색 칸 32개의 띠 색에 2차 곡면을 맞춘다 → (6,3) 계수. 좌표 단위는 칸.

    말 실루엣이 띠까지 걸친 칸은 곡면에서 멀리 떨어지므로 반복해서 뺀다.
    """
    rc = np.array([(r, c) for r in range(8) for c in range(8) if (r + c) % 2 == parity], np.float32)
    vals = ring[rc[:, 0].astype(int), rc[:, 1].astype(int)]
    A = _quad_terms(rc[:, 1], rc[:, 0])
    keep = np.ones(len(vals), bool)
    coef = None
    for _ in range(iters):
        coef = np.linalg.lstsq(A[keep], vals[keep], rcond=None)[0]
        res = np.linalg.norm((A @ coef - vals) * [0.7, 1.0, 1.0], axis=1)
        med = float(np.median(res[keep]))
        mad = float(np.median(np.abs(res[keep] - med))) * 1.4826
        new = res <= max(med + 3.0 * mad, floor)
        if new.sum() < 8 or (new == keep).all():
            break
        keep = new
    return coef


def residual_map(warp: np.ndarray, size: int = 560):
    """각 픽셀이 자기 칸의 예상 색에서 얼마나 떨어져 있는지.

    반환 (혼합 거리, 색만 거리, 칸 대표색).
    그림자는 밝기만 변하고 색은 그대로라, 색만 보면 그림자가 걸러진다.
    반대로 흰·회색 물체는 색 차이가 없어 혼합 거리가 필요하다.

    색(a,b) 기준은 위치마다 따로 잡는다 (칸 띠 색에 맞춘 2차 곡면).
    창가 빛처럼 보드 한쪽만 물들면 64칸 전체 기준으로는 그쪽 흰 칸이 통째로 물체로
    잡혔다 (2026-10-01: a1 쪽 흰 칸 a+14 b-10 → b3 가짜 말, c3 가 c2 와 붙어 지름 45mm).
    밝기(L)는 64칸 전체 기준 그대로 둔다. 위치별로 잡으면 문턱이 내려가 그림자가 잡혔다.
    """
    lab = cv2.cvtColor(cv2.GaussianBlur(warp, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
    ref = square_colors(lab, size)
    cell = size // 8
    parity = ((np.arange(size)[:, None] // cell) + (np.arange(size)[None, :] // cell)) % 2
    ring = ring_colors(lab, size)
    yy, xx = np.mgrid[0:size, 0:size].astype(np.float32) / cell - 0.5
    terms = _quad_terms(xx, yy)
    expected = np.zeros_like(lab)
    for p in (0, 1):
        sel = parity == p
        expected[sel, 0] = ref[p][0]
        expected[sel, 1:] = (terms[sel] @ color_surface(ring, p))[:, 1:]
    # 밝기(L)는 그림자에 약하므로 색(a,b)에 가중치를 더 준다
    d = lab - expected
    mixed = np.sqrt(0.5 * d[..., 0] ** 2 + d[..., 1] ** 2 + d[..., 2] ** 2)
    chroma = np.sqrt(d[..., 1] ** 2 + d[..., 2] ** 2)
    return mixed, chroma, ref


# ── 붙은 말 나누기 (2026-10-22) ─────────────────────────────────────────────
# 붙어 선 말 둘은 색 마스크에서 한 덩어리가 된다 → 그 가운데 말 하나로 잡혀 작업환경 스냅샷과
# 경로 계획기가 틀린 장애물을 본다. 말 하나의 실루엣 크기는 위치마다 계산할 수 있다
# (정면화 좌표에서 소실점 = 카메라 바로 아래 점. 높이 z 인 점은 소실점에서 H/(H-z) 배로 밀려 보인다):
#     폭(소실점 방향에 직각)  ≈ 윗면 지름            = D·H/(H-h)
#     길이(소실점 방향)        ≈ D/2 + 밀림 + 윗면 지름/2, 밀림 = r_바닥·h/(H-h)
# 실측 (사진 43장): 말 하나 폭/기대 0.99~1.24, 길이/기대 0.90~1.28, 넓이/기대 약 1.
#                 붙은 두 말 폭/기대 1.25~1.59, 길이/기대 1.93~2.09, 넓이 1.17~1.28칸.
# 폭만 보면 쓰러진 말 하나(폭 2.3배, 넓이 말 하나)도 둘로 보이므로, 개수는 넓이로 정하고
# 모양(폭 또는 길이)이 받쳐 줄 때만 나눈다.
SPLIT_PIECE_D_MM = 22.0
SPLIT_PIECE_H_MM = 48.0        # 높이를 모를 때
SPLIT_FILL = 0.85              # 실루엣 넓이 / (기대 폭 × 기대 길이)
SPLIT_SHAPE_W = 1.35
SPLIT_SHAPE_L = 1.45
SPLIT_MAX = 4


def expected_single(r_px: float, size: int, board_mm: float, camera_height_mm: float,
                    piece_height_mm: float) -> tuple[float, float, float]:
    """정면화 좌표에서 소실점과 r_px 떨어진 (실루엣 중심) 말 하나의 (폭, 길이, 넓이) px."""
    px_mm = size / board_mm
    k = piece_height_mm / (camera_height_mm - piece_height_mm)
    w = SPLIT_PIECE_D_MM * px_mm * camera_height_mm / (camera_height_mm - piece_height_mm)
    r_base = r_px / (1 + k / 2)
    length = SPLIT_PIECE_D_MM * px_mm / 2 + r_base * k + w / 2
    return w, length, SPLIT_FILL * w * length


def split_merged(comp_mask: np.ndarray, vp_warp, size: int, board_mm: float,
                 camera_height_mm: float, piece_height_mm: float | None) -> list[np.ndarray]:
    """한 덩어리가 말 몇 개인지 보고, 둘 이상이면 픽셀을 그 수로 군집화해 나눈다."""
    ys, xs = np.nonzero(comp_mask)
    P = np.c_[xs, ys].astype(np.float32)
    c = P.mean(axis=0)
    u = c - np.asarray(vp_warp, np.float32)
    r = float(np.linalg.norm(u))
    if r < 1e-6:
        return [comp_mask]
    u /= r
    perp = np.array([-u[1], u[0]], np.float32)
    w_exp, l_exp, a_exp = expected_single(r, size, board_mm, camera_height_mm,
                                          piece_height_mm or SPLIT_PIECE_H_MM)
    n = int(round(len(P) / a_exp))
    wr, lr = float(np.ptp(P @ perp)) / w_exp, float(np.ptp(P @ u)) / l_exp
    if n < 2 or (wr < SPLIT_SHAPE_W and lr < SPLIT_SHAPE_L):
        return [comp_mask]
    n = min(n, SPLIT_MAX)
    cv2.setRNGSeed(0)
    _, lab, centers = cv2.kmeans(P, n, None, (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 0.1),
                                 5, cv2.KMEANS_PP_CENTERS)
    # k-평균은 겹친 부분을 직선으로 잘라 한쪽에 몰아준다 (합성 시험: 위치 오차 최대 5.5 mm).
    # 말 하나의 기대 실루엣(소실점 방향으로 늘어난 타원) 안의 픽셀로 중심을 다시 잡는다 — 겹친 픽셀은 나눠 쓴다.
    parts = []
    for c0 in centers:
        c = np.asarray(c0, np.float32)
        for _ in range(6):
            uu = c - np.asarray(vp_warp, np.float32)
            uu /= max(float(np.linalg.norm(uu)), 1e-6)
            pp = np.array([-uu[1], uu[0]], np.float32)
            we, le, _ = expected_single(float(np.linalg.norm(c - np.asarray(vp_warp))), size,
                                        board_mm, camera_height_mm, piece_height_mm or SPLIT_PIECE_H_MM)
            d = P - c
            inside = ((d @ pp) / (we / 2)) ** 2 + ((d @ uu) / (le / 2)) ** 2 <= 1.0
            if inside.sum() < 10:
                break
            c_new = P[inside].mean(axis=0)
            if float(np.linalg.norm(c_new - c)) < 0.2:
                c = c_new
                break
            c = c_new
        m = np.zeros_like(comp_mask, dtype=bool)
        m[ys[inside], xs[inside]] = True
        parts.append(m)
    return parts


# ── 보드 밖으로 넘어간 실루엣 (2026-11-10) ───────────────────────────────────
# 정면화는 격자 안만 잘라 왔다. 카메라가 636 mm 높이라 가장자리 줄의 말은 윗부분이 격자 밖
# 종이 위로 기울어 보이는데, 그 부분이 통째로 빠졌다 → 화면 마스크가 격자선에서 잘리고,
# 실루엣이 짧아져 밀림·높이 추정이 작게 나오고(h6 0 mm, h5 10 mm), 바닥점 보정이 틀어진다.
# 격자 둘레로 여백을 더 정면화해 그 안에서 안쪽 실루엣과 이어진 픽셀만 붙인다.
# 여백의 기준색은 칸 색이 아니라 여백 자체의 중앙값(보드 종이)이다. 유채색 물체일 때만 쓴다 —
# 여백 바깥 타공판·테이프·그리퍼는 무채색이라 색차로 걸러지지만, 밝기까지 보면 구별이 안 된다.
MARGIN_CELLS = 0.5          # 48 mm 말, 반지름 300 px 에서 밀림 ≈ 0.4칸
MARGIN_MAX_RATIO = 1.0      # 여백 쪽 픽셀이 안쪽보다 많으면 말이 아니라 손 등이 걸친 것 → 안쪽만 쓴다


def detect(image: np.ndarray, quad, size: int = 560, min_cell_area: float = 0.10,
           max_cell_area: float = 2.5, cover_threshold: float = 0.10,
           border_px: int = 6, max_aspect: float = 3.0, edge_min_depth: float = 0.35,
           K=None, camera_height_mm: float | None = None, board_mm: float = 280.0,
           piece_height_mm: float | None = None, chroma_only=None, chroma_thr: float = 12.0,
           height_estimator: "HeightEstimator | None" = None, margin_cells: float = MARGIN_CELLS):
    """물체 높이는 기본적으로 화면에서 자동 추정한다 (HeightEstimator).
    piece_height_mm 을 주면 그 값으로 고정한다."""
    """(pieces, occupancy dict, debug) — occupancy 는 칸별 덮인 비율."""
    m = int(round(size / 8 * margin_cells))
    full = size + 2 * m
    dst = np.float32([[m, m], [m + size, m], [m + size, m + size], [m, m + size]])
    H = cv2.getPerspectiveTransform(np.float32(quad), dst)          # 정면화(여백 포함) 좌표
    warp_full = cv2.warpPerspective(image, H, (full, full))
    warp = warp_full[m:m + size, m:m + size]
    mixed, chroma, ref = residual_map(warp, size)

    def auto_threshold(res, floor):
        med = float(np.median(res))
        mad = float(np.median(np.abs(res - med))) + 1e-6
        return max(med + 6.0 * mad, floor)

    thr = auto_threshold(mixed, 12.0)
    k = np.ones((5, 5), np.uint8)
    # 격자선(칸 경계의 무채색 띠)을 걷어내고 덩어리만 본다. 11-17: 48 mm 말은 작고 밝아서
    # 격자선 픽셀이 더 많았고, 판정값이 기준 12 를 오락가락했다 (13.0 / 11.6) → 놓은 뒤 사진에서
    # 혼합 거리로 넘어가 흰 칸 위 밝은 머리를 놓쳐 중심이 12 mm 밀렸다. 걷어내면 19.4 / 16.1.
    rough = cv2.morphologyEx((mixed > thr).astype(np.uint8), cv2.MORPH_OPEN, k) > 0
    if chroma_only is None:
        # 잡힌 영역이 유채색이면 색만 보는 쪽이 그림자를 걸러 더 정확하다.
        # 중앙값은 그림자에 눌리므로 상위 분위수로 본다 (실측: 갈색 28 / 흰색 9).
        chroma_only = bool(rough.any() and float(np.percentile(chroma[rough], 88)) >= chroma_thr)
    if chroma_only:
        res = chroma
        thr = auto_threshold(chroma, 12.0)   # 그림자 색차는 5 이하, 물체는 16 이상 (실측)
    else:
        res = mixed
    mask = (res > thr).astype(np.uint8) * 255
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)

    inner = np.zeros((full, full), bool)
    inner[m:m + size, m:m + size] = True
    res_full = np.zeros((full, full), np.float32)
    res_full[inner] = res.ravel()
    mask_full = np.zeros((full, full), np.uint8)
    mask_full[inner] = mask.ravel()
    if m > 0 and chroma_only:
        lab_f = cv2.cvtColor(cv2.GaussianBlur(warp_full, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
        paper = np.median(lab_f[~inner], axis=0)
        res_m = np.sqrt((lab_f[..., 1] - paper[1]) ** 2 + (lab_f[..., 2] - paper[2]) ** 2)
        res_full[~inner] = res_m[~inner]
        mm = ((res_m > thr) & ~inner).astype(np.uint8) * 255
        mm = cv2.morphologyEx(mm, cv2.MORPH_OPEN, k)
        # 격자선 쪽 한 줄은 안쪽 마스크와 붙도록 닫기를 전체에 건다 (안쪽은 이미 닫혀 있어 그대로)
        mask_full = np.maximum(mask_full, mm)
        mask_full = np.where(inner, mask_full,
                             cv2.morphologyEx(mask_full, cv2.MORPH_CLOSE, k)).astype(np.uint8)

    vp = None
    vp_warp = None             # 여백 포함 정면화 좌표
    if K is not None:
        vp, _ = vertical_vanishing_point(quad, K, board_mm)
        if vp is not None:
            vw = H @ np.array([vp[0], vp[1], 1.0])
            vp_warp = (float(vw[0] / vw[2]), float(vw[1] / vw[2])) if abs(vw[2]) > 1e-9 else None
    cell = size / 8
    cell_area = cell * cell
    n, labels = cv2.connectedComponents(mask_full, connectivity=8)
    Hinv = np.linalg.inv(H)
    pieces: list[ColorPiece] = []
    for i in range(1, n):
        comp_mask = labels == i
        in_mask = comp_mask & inner
        n_in = int(in_mask.sum())
        if n_in == 0:
            continue                                  # 여백에만 있는 것은 보드 위 물체가 아니다
        if int(comp_mask.sum()) - n_in > MARGIN_MAX_RATIO * n_in:
            comp_mask = in_mask
        area = float(comp_mask.sum()) / cell_area
        if not (min_cell_area <= area <= max_cell_area):
            continue
        # 테두리·모양 규칙은 예전처럼 격자 안 부분으로 본다
        ys, xs = np.nonzero(in_mask)
        x, y = int(xs.min()) - m, int(ys.min()) - m
        bw, bh = int(xs.max()) - int(xs.min()) + 1, int(ys.max()) - int(ys.min()) + 1
        # 보드 테두리에 붙은 조각은 대개 격자가 살짝 어긋나 생긴 것이다 (얇고 무채색).
        # 그런데 카메라를 636 mm 로 올린 뒤(2026-10-20) 가장자리 줄의 말은 윗부분이 바깥으로
        # 기울어 보여 테두리에 닿는다 → 예전 규칙은 진짜 말까지 버렸다 (2026-10-22 b1 교정점).
        # 테두리에 닿아도 두께가 있고 유채색이면 말로 본다. 검은 그리퍼·흑백 조각은 여전히 버린다.
        if x <= border_px or y <= border_px or x + bw >= size - border_px or y + bh >= size - border_px:
            if min(bw, bh) < edge_min_depth * cell:
                continue
            if float(np.median(chroma[in_mask[m:m + size, m:m + size]])) < chroma_thr:
                continue
        if max(bw, bh) / max(1, min(bw, bh)) > max_aspect:
            continue
        parts = [comp_mask]
        if vp_warp is not None and camera_height_mm:
            parts = split_merged(comp_mask, vp_warp, size, board_mm, camera_height_mm,
                                 piece_height_mm or (height_estimator.value if height_estimator else None))
        for comp_mask in parts:
            area = float(comp_mask.sum()) / cell_area if len(parts) > 1 else area
            w = np.clip(res_full - thr, 0, None) * comp_mask
            if w.sum() > 0:
                ys, xs = np.nonzero(comp_mask)
                ww = w[ys, xs]
                cx, cy = float((xs * ww).sum() / ww.sum()), float((ys * ww).sum() / ww.sum())
            else:
                ys, xs = np.nonzero(comp_mask)
                cx, cy = float(xs.mean()), float(ys.mean())
            col, row = int((cx - m) // cell), int((cy - m) // cell)
            if not (0 <= col < 8 and 0 <= row < 8):
                continue
            comp = comp_mask.astype(np.uint8)
            cover = float(comp[m + row * int(cell):m + (row + 1) * int(cell),
                               m + col * int(cell):m + (col + 1) * int(cell)].sum()) / cell_area
            cnts, _ = cv2.findContours(comp, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            poly = max(cnts, key=cv2.contourArea).reshape(-1, 2).astype(np.float32)
            poly_px = cv2.perspectiveTransform(poly.reshape(1, -1, 2), Hinv)[0]
            c_px = cv2.perspectiveTransform(np.float32([[[cx, cy]]]), Hinv)[0][0]
            center = tuple(map(float, c_px))
            lean = 0.0
            height_mm = None
            diameter_mm = None
            radius = 0.0
            if vp is not None and camera_height_mm:
                # 실루엣을 (소실점 방향, 수직) 축으로 재서 밀림과 폭을 구한다
                pts = np.asarray(poly_px, np.float32)
                ctr = pts.mean(axis=0)
                u = ctr - np.asarray(vp, np.float32)
                radius = float(np.linalg.norm(u))
                if radius > 1e-6:
                    u = u / radius
                    perp = np.array([-u[1], u[0]], np.float32)
                    along = (pts - ctr) @ u
                    across = (pts - ctr) @ perp
                    width_px = float(across.max() - across.min())
                    length_px = float(along.max() - along.min())
                    shift = max(0.0, length_px - width_px)
                    if piece_height_mm:
                        height_mm = float(piece_height_mm)
                    elif radius >= (height_estimator.min_radius_px if height_estimator else 60.0):
                        height_mm = camera_height_mm * shift / max(radius + shift, 1e-6)
                        if height_estimator is not None and len(parts) == 1:
                            height_estimator.add(height_mm)
                    elif height_estimator is not None:
                        height_mm = height_estimator.value        # 중앙 근처면 그동안의 평균을 쓴다
                    elif height_estimator is None:
                        height_mm = None
                    if height_mm:
                        mm_per_px = board_mm / 8.0 / cell
                        diameter_mm = width_px * mm_per_px * (camera_height_mm - height_mm / 2) / camera_height_mm
            if vp is not None and height_mm and camera_height_mm:
                # 높이 z 인 점은 소실점 기준 H/(H-z) 배로 밀려 보인다.
                # 실루엣 중심의 평균 높이를 물체 높이의 절반으로 본다.
                z = min(height_mm / 2.0, camera_height_mm * 0.9)
                v = np.asarray(vp, float)
                center = tuple(v + (np.asarray(c_px, float) - v) * (camera_height_mm - z) / camera_height_mm)
                lean = float(np.linalg.norm(np.asarray(c_px, float) - np.asarray(center)))
            # 칸은 보정된 바닥 좌표로 다시 판정한다
            b = cv2.perspectiveTransform(np.float32([[center]]), H)[0][0] - m
            col2, row2 = int(np.clip(b[0] // cell, 0, 7)), int(np.clip(b[1] // cell, 0, 7))
            pieces.append(ColorPiece(center, poly_px, f"{FILES[col2]}{row2 + 1}", area, cover,
                                     silhouette_center_px=tuple(map(float, c_px)),
                                     lean_px=lean, est_height_mm=height_mm,
                                     est_diameter_mm=diameter_mm, radius_px=radius))

    occupancy = {}
    for r in range(8):
        for c in range(8):
            sub = mask[int(r * cell):int((r + 1) * cell), int(c * cell):int((c + 1) * cell)]
            occupancy[f"{FILES[c]}{r + 1}"] = float(sub.mean()) / 255.0
    debug = {"warp": warp, "mask": mask, "residual": res, "threshold": thr,
             "warp_full": warp_full, "mask_full": mask_full, "margin_px": m,
             "chroma_only": chroma_only,
             "square_colors": ref, "occupied": [s for s, v in occupancy.items() if v >= cover_threshold]}
    return pieces, occupancy, debug


def yolo_labels(pieces, quad, image_shape) -> tuple[str, str]:
    """(piece seg 라벨, board pose 라벨) — 학습 데이터 자동 생성용."""
    h, w = image_shape[:2]
    seg = []
    for p in pieces:
        pts = " ".join(f"{x / w:.6f} {y / h:.6f}" for x, y in p.polygon_px)
        seg.append(f"0 {pts}")
    q = np.float32(quad)
    x0, y0 = q[:, 0].min(), q[:, 1].min()
    x1, y1 = q[:, 0].max(), q[:, 1].max()
    cx, cy = (x0 + x1) / 2 / w, (y0 + y1) / 2 / h
    bw, bh = (x1 - x0) / w, (y1 - y0) / h
    kp = " ".join(f"{x / w:.6f} {y / h:.6f} 2" for x, y in q)
    return "\n".join(seg), f"0 {cx:.6f} {cy:.6f} {bw:.6f} {bh:.6f} {kp}"


class HeightEstimator:
    """물체 높이를 화면에서 계속 추정해 평균낸다.

    물체는 높이가 있을수록 수직 소실점에서 멀어지는 쪽으로 늘어나 보인다.
    늘어난 길이(밀림) = 길이 - 폭 이고, 소실점까지 거리 r 과 카메라 높이 H 로부터
        h = H * 밀림 / (r + 밀림)
    소실점 근처(r 이 작음)에서는 추정이 약하지만, 그곳은 보정량 자체가 작아 문제되지 않는다.
    """

    def __init__(self, min_radius_px: float = 60.0, window: int = 60) -> None:
        self.min_radius_px = min_radius_px
        self.samples: list[float] = []
        self.window = window

    def add(self, height_mm: float) -> None:
        self.samples.append(float(height_mm))
        if len(self.samples) > self.window:
            del self.samples[0]

    @property
    def value(self) -> float | None:
        return float(np.median(self.samples)) if len(self.samples) >= 3 else None

    @property
    def spread(self) -> float | None:
        if len(self.samples) < 3:
            return None
        v = np.array(self.samples)
        return float(np.median(np.abs(v - np.median(v))))
