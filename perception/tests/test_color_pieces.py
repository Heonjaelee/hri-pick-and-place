"""색 기반 물체 검출 (tools/color_pieces.py) 시험.

2026-10-01: 창가 빛으로 보드 a1 쪽 흰 칸만 분홍·보라로 물들자 (a+14 b-10)
그 흰 칸이 물체로 잡혔다. 색 기준을 위치별로 잡도록 고친 뒤의 회귀 시험이다.
"""
from __future__ import annotations

import pathlib
import sys

import cv2
import numpy as np
import pytest

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))

import color_pieces  # noqa: E402

CELL = 60

# 2026-10-01 실측 칸별 색 (a, b; 0 이 무채색). 행 = 1..8 랭크, 열 = a..h.
# 말이 있던 칸(g1, c3, f4)은 이웃 같은 색 칸 값으로 채웠다.
MEASURED_A = [[+2, +14, +2, +10, +2, -2, +2, -4],
              [+13, +2, +11, +2, +0, +1, -1, +2],
              [+3, +8, +2, +1, +1, -2, +1, -3],
              [+4, +3, +2, +2, -2, -2, -2, +2],
              [+3, +1, +3, -2, +3, -2, +2, -3],
              [-3, +3, -3, +3, -2, +3, -3, +3],
              [+2, -3, +3, -3, +2, -3, +2, -4],
              [-3, +2, -4, +2, -3, +3, -3, +2]]
MEASURED_B = [[-2, -10, -3, -10, -3, -1, -2, +1],
              [-10, -2, -9, -2, -3, -1, +1, -2],
              [-3, -7, -2, -2, -1, +0, -1, +0],
              [-5, -2, -3, -2, +0, +0, +0, -2],
              [-2, -1, -2, +0, -2, -1, -2, +0],
              [+1, -2, +1, -2, +0, -3, +0, -2],
              [-3, +2, -2, +1, -3, +1, -3, +1],
              [+1, -3, +2, -2, +1, -3, +1, -3]]


def synthetic_board(tinted=False, pieces=()):
    """정면 8x8 보드 (BGR). tinted 면 칸 색을 실측표대로 입힌다 (a1 쪽 흰 칸이 분홍·보라)."""
    size = CELL * 8
    lab = np.zeros((size, size, 3), np.float32)
    for r in range(8):
        for c in range(8):
            blk = lab[r * CELL:(r + 1) * CELL, c * CELL:(c + 1) * CELL]
            blk[..., 0] = 232 if (r + c) % 2 else 78
            blk[..., 1] = 128 + (MEASURED_A[r][c] if tinted else 0)
            blk[..., 2] = 128 + (MEASURED_B[r][c] if tinted else 0)
    img = cv2.cvtColor(lab.astype(np.uint8), cv2.COLOR_LAB2BGR)
    for col, row, bgr in pieces:          # 칸 가운데 노란 원 (지름 0.65칸)
        cv2.circle(img, (int((col + 0.5) * CELL), int((row + 0.5) * CELL)), int(CELL * 0.33), bgr, -1)
    quad = np.float32([[0, 0], [size, 0], [size, size], [0, size]])
    return img, quad


YELLOW = (60, 170, 200)


def squares(found):
    return sorted(p.square for p in found)


def test_untinted_board_finds_only_pieces():
    img, quad = synthetic_board(pieces=[(2, 2, YELLOW), (6, 0, YELLOW)])
    found, _, _ = color_pieces.detect(img, quad, size=480)
    assert squares(found) == ["c3", "g1"]


def test_tinted_corner_is_not_a_piece():
    img, quad = synthetic_board(tinted=True, pieces=[(2, 2, YELLOW), (6, 0, YELLOW)])
    found, _, _ = color_pieces.detect(img, quad, size=480)
    assert squares(found) == ["c3", "g1"]


def test_piece_next_to_tint_keeps_its_size():
    """물든 칸이 옆 말과 붙어 한 덩어리가 되면 안 된다 (c3 가 c2 와 붙어 지름 45mm 로 나왔다)."""
    img, quad = synthetic_board(tinted=True, pieces=[(2, 2, YELLOW)])
    found, _, _ = color_pieces.detect(img, quad, size=480)
    assert squares(found) == ["c3"]
    assert found[0].area_cells < 0.6


def test_dense_rank_still_found():
    """한 줄을 꽉 채워도 칸 띠는 바닥색이라 기준이 말 색으로 끌려가지 않는다."""
    img, quad = synthetic_board(pieces=[(c, 0, YELLOW) for c in range(8)])
    found, _, _ = color_pieces.detect(img, quad, size=480, border_px=0)
    assert len(found) >= 6


TINT_FRAME = ROOT / "data/ocams/tint_20261001_a.png"
# 같은 프레임에서 뷰어와 같은 방식(YOLO 보드 + BoardTracker)으로 잡은 보드 네 모서리
TINT_QUAD = np.float32([[387.3, 104.9], [901.4, 112.9], [894.1, 629.2], [379.1, 623.5]])


@pytest.mark.skipif(not TINT_FRAME.exists(), reason="실측 프레임 없음")
def test_real_tinted_frame():
    """실측: 말 3개 (c3, f4, g1, 지름 약 22mm). 고치기 전에는 b3 가짜 말 + c3 지름 45mm."""
    sys.path.insert(0, str(ROOT / "tools"))
    from undistort import Undistorter
    img = cv2.imread(str(TINT_FRAME))
    found, _, _ = color_pieces.detect(img, TINT_QUAD, K=Undistorter.from_config().K,
                                      camera_height_mm=501, board_mm=269, piece_height_mm=48)
    assert squares(found) == ["c3", "f4", "g1"]
    for p in found:
        assert 17 <= p.est_diameter_mm <= 27, (p.square, p.est_diameter_mm)


# ── 보드 가장자리 줄 (2026-10-22) ─────────────────────────────────────────
# 카메라를 636 mm 로 올린 뒤, 가장자리 줄의 말은 윗부분이 바깥으로 기울어 보여 정면화 영상의
# 테두리에 닿는다. 예전 규칙(테두리에 닿으면 버림)은 교정점 b1 의 말을 놓쳤다.
# 테두리에 닿아도 두께가 있고 유채색이면 말로 본다. 그리퍼(검정)는 여전히 버린다.
EDGE_CASES = [
    # (사진, 격자, 카메라 높이, 기대 칸)
    ("place_230_-60.png", [[598.2, 123.9], [999.3, 133.3], [990.6, 539.7], [584.9, 530.3]], 636, ["b1"]),
    ("place_295_0.png", [[378.6, 144.3], [893.1, 154.6], [885.5, 669.5], [369.7, 664.3]], 501, ["e3"]),
    ("place_245_0.png", [[378.5, 144.6], [892.6, 154.1], [885.9, 669.9], [370.1, 664.0]], 501, []),
]


@pytest.mark.parametrize("name,quad,cam_h,expected", EDGE_CASES)
def test_edge_row_piece_found_gripper_ignored(name, quad, cam_h, expected):
    """b1: 가장자리 줄에 선 말 (예전에는 못 잡음).
    e3 + 테두리의 검은 그리퍼 조각 / 그리퍼에 거의 가린 말 → 그리퍼는 말이 아니다."""
    path = ROOT / "data/ocams" / name
    if not path.exists():
        pytest.skip("실측 프레임 없음")
    from undistort import Undistorter
    found, _, _ = color_pieces.detect(cv2.imread(str(path)), np.float32(quad),
                                      K=Undistorter.from_config().K, camera_height_mm=cam_h,
                                      board_mm=269, piece_height_mm=48)
    assert squares(found) == expected


# ── 붙은 말 나누기 (2026-10-22) ─────────────────────────────────────────────
# 붙어 선 말 둘이 한 덩어리로 잡혀, 작업환경 스냅샷이 그 가운데 말 하나로 기록했다.
QUADS = {
    "view_20261022_163357": [[595.1, 122.3], [999.2, 133.3], [990.0, 538.7], [584.9, 530.3]],
    "view_20261022_163703": [[594.9, 122.1], [999.2, 133.8], [989.3, 538.7], [585.6, 530.1]],
    "view_20261022_155935": [[595.5, 122.2], [999.8, 133.2], [990.2, 538.7], [585.3, 530.1]],
    "place_292_60": [[595.0, 122.5], [998.9, 133.0], [990.0, 539.0], [585.1, 530.1]],
    "place_258_40": [[595.1, 122.3], [999.3, 133.2], [989.9, 538.7], [585.0, 530.2]],
    "place_420_90": [[379.0, 143.7], [892.9, 154.5], [884.2, 669.1], [371.0, 664.2]],
    "edge_lean_20261110": [[597.5, 121.2], [1001.8, 133.1], [989.7, 539.1], [587.6, 530.1]],
}


def _frame(name):
    path = ROOT / "data/ocams" / f"{name}.png"
    if not path.exists():
        pytest.skip("실측 프레임 없음")
    return cv2.imread(str(path)), np.float32(QUADS[name])


def _detect(img, quad, cam_h=636):
    from undistort import Undistorter
    return color_pieces.detect(img, quad, K=Undistorter.from_config().K, camera_height_mm=cam_h,
                               board_mm=269, piece_height_mm=48)[0]


def test_touching_pair_is_split_where_they_really_are():
    """e4·f4 에 붙어 선 말 둘 (163357) → 둘. 집어 옮기지 않은 f4 의 위치는, 나중에 떨어져
    따로 잡힌 사진(163703)과 2 px (약 1.3 mm) 안에서 같아야 한다 (실측 0.5 mm)."""
    merged = _detect(*_frame("view_20261022_163357"))
    apart = _detect(*_frame("view_20261022_163703"))
    assert squares(merged) == ["e4", "f4"] and squares(apart) == ["e4", "f4"]
    f4_m = next(p for p in merged if p.square == "f4").center_px
    f4_a = next(p for p in apart if p.square == "f4").center_px
    assert np.linalg.norm(np.subtract(f4_m, f4_a)) < 2.0


def test_single_piece_is_not_split():
    """로봇이 놓은 말 하나 (가운데·가장자리) 와 가장자리에 쓰러진 말 하나 (폭이 2.3배) 는 그대로 하나."""
    for name, cam_h in (("place_292_60", 636), ("place_258_40", 636), ("place_420_90", 501)):
        img, quad = _frame(name)
        assert len(_detect(img, quad, cam_h)) == 1, name


@pytest.mark.parametrize("angle", range(0, 360, 45))
def test_synthetic_touching_pair_any_direction(angle):
    """빈 보드에 실제 말 두 개를 중심 간격 25 mm (맞닿음) 로 오려 붙인다. 어느 방향이든
    둘로 나뉘고, 각각 따로 붙였을 때의 위치와 3 mm 안 (합성 실측 최대 2.0 mm)."""
    import math
    empty, quad = _frame("view_20261022_155935")

    def cut(name):
        img, q = _frame(name)
        p = _detect(img, q)[0]
        m = np.zeros(img.shape[:2], np.uint8)
        cv2.fillPoly(m, [np.int32(p.polygon_px)], 255)
        return img, m, np.asarray(p.center_px)

    def paste(dst, src, m, d):
        M = np.float32([[1, 0, d[0]], [0, 1, d[1]]])
        s = cv2.warpAffine(src, M, dst.shape[1::-1])
        mm = cv2.warpAffine(m, M, dst.shape[1::-1])
        out = dst.copy()
        out[mm > 0] = s[mm > 0]
        return out

    A, mA, cA = cut("place_292_60")
    B, mB, cB = cut("place_258_40")
    px_mm = 51 / 33.6
    t = math.radians(angle)
    d = cA + 25.0 * px_mm * np.array([math.cos(t), math.sin(t)]) - cB
    alone = [_detect(paste(empty, A, mA, (0, 0)), quad)[0].center_px,
             _detect(paste(empty, B, mB, d), quad)[0].center_px]
    both = [p.center_px for p in _detect(paste(paste(empty, A, mA, (0, 0)), B, mB, d), quad)]
    assert len(both) == 2
    err = min(max(np.linalg.norm(np.subtract(both[0], alone[0])), np.linalg.norm(np.subtract(both[1], alone[1]))),
              max(np.linalg.norm(np.subtract(both[0], alone[1])), np.linalg.norm(np.subtract(both[1], alone[0]))))
    assert err / px_mm < 3.0, err / px_mm


# ── 격자 밖으로 기운 실루엣 (2026-11-10) ──────────────────────────────────────
def _board_on_paper(pad=CELL):
    """흰 종이 여백(pad px) 위의 보드. 여백 바깥은 없다 (종이가 영상 끝까지)."""
    img, quad = synthetic_board()
    big = np.full((img.shape[0] + 2 * pad, img.shape[1] + 2 * pad, 3), 0, np.uint8)
    big[:] = cv2.cvtColor(np.uint8([[[232, 128, 128]]]), cv2.COLOR_LAB2BGR)[0, 0]
    big[pad:pad + img.shape[0], pad:pad + img.shape[1]] = img
    return big, quad + pad, pad


def test_silhouette_past_board_edge_is_kept():
    """h 열 말의 윗부분이 격자 밖 종이 위로 넘어가도 실루엣에 들어간다. 여백 0 이면 예전처럼 잘린다."""
    img, quad, pad = _board_on_paper()
    right = pad + 8 * CELL
    cv2.ellipse(img, (int(right - 0.3 * CELL), pad + int(3.5 * CELL)), (int(0.6 * CELL), int(0.33 * CELL)),
                0, 0, 360, YELLOW, -1)                    # 격자선을 0.3칸 넘는다
    found, _, _ = color_pieces.detect(img, quad, size=480)
    assert squares(found) == ["h4"]
    assert found[0].polygon_px[:, 0].max() > right + 0.2 * CELL
    clipped, _, _ = color_pieces.detect(img, quad, size=480, margin_cells=0)
    assert clipped[0].polygon_px[:, 0].max() <= right + 2


def test_margin_adds_only_colored_pixels_touching_a_piece():
    """여백의 무채색(타공판·그리퍼)은 붙지 않고, 여백에만 있는 유채색은 말이 아니다."""
    img, quad, pad = _board_on_paper()
    right = pad + 8 * CELL
    cy = pad + int(3.5 * CELL)
    cv2.circle(img, (int(right - 0.45 * CELL), cy), int(0.33 * CELL), YELLOW, -1)
    cv2.rectangle(img, (right + 2, cy - 10), (right + CELL // 2, cy + 10), (60, 60, 60), -1)   # 회색 막대
    cv2.circle(img, (right + CELL // 3, pad + int(6.5 * CELL)), int(0.2 * CELL), YELLOW, -1)  # 여백에만
    found, _, _ = color_pieces.detect(img, quad, size=480)
    assert squares(found) == ["h4"]
    assert found[0].polygon_px[:, 0].max() < right - 0.1 * CELL + 3


def test_real_edge_pieces_full_silhouette():
    """실측 (2026-11-10): h5·h8 말 윗부분이 격자 밖으로 넘어갔다. 잘렸을 때 자동 높이 9.6·11.3 mm
    (실제 48 mm) → 전체 실루엣이면 40 mm 이상."""
    from undistort import Undistorter
    img, quad = _frame("edge_lean_20261110")
    found = color_pieces.detect(img, quad, K=Undistorter.from_config().K, camera_height_mm=636,
                                board_mm=269, piece_height_mm=None)[0]
    h = {p.square: p.est_height_mm for p in found}
    assert h["h5"] > 40 and h["h8"] > 40, h
