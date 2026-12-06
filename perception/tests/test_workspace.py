"""작업환경 스냅샷 (tools/workspace.py). 카메라 없이 검출 결과(보드 mm)를 직접 넣는다."""
from __future__ import annotations

import pathlib
import sys

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))

from workspace import Snapshot, WorkspaceRecorder, square_of  # noqa: E402

BOARD = 269.0
CELL = BOARD / 8
A, B, C = (2.5 * CELL, 2.5 * CELL), (5.5 * CELL, 2.5 * CELL), (3.5 * CELL, 6.5 * CELL)


def rec(**kw) -> WorkspaceRecorder:
    return WorkspaceRecorder(BOARD, 48.0, **kw)


def test_square_names_match_color_pieces():
    assert square_of((0.5 * CELL, 0.5 * CELL), BOARD) == "a1"
    assert square_of(A, BOARD) == "c3"
    assert square_of((7.9 * CELL, 7.9 * CELL), BOARD) == "h8"
    assert square_of((-1.0, 10.0), BOARD) is None


def test_median_position_and_jitter():
    r = rec()
    for k in range(15):
        j = (k % 3 - 1) * 1.0                       # ±1 mm 흔들림
        r.observe([(A[0] + j, A[1] - j), B], refit_used=32, arm_at_zero=True)
    snap, why = r.build(source_mm=A, destination_mm=C)
    assert snap is not None, why
    assert [p.square for p in snap.pieces] == ["c3", "f3"]
    a = snap.pieces[0]
    assert a.board_mm == pytest.approx(A, abs=0.01)
    assert a.spread_mm == pytest.approx(2 ** 0.5, abs=0.01)
    assert snap.arm_check == "zero" and snap.frames == 15


def test_flicker_dropped_but_steady_piece_kept():
    """15 프레임 중 11번(73%) 보인 말은 버리고, 12번(80%) 보인 말은 남긴다."""
    r = rec()
    for k in range(15):
        frame = [A]
        if k < 11:
            frame.append(B)
        if k < 12:
            frame.append(C)
        r.observe(frame, 32, True)
    snap, _ = r.build()
    assert {p.square for p in snap.pieces} == {"c3", "d7"}


def test_frames_with_arm_in_view_or_bad_grid_are_ignored():
    r = rec()
    for _ in range(10):
        r.observe([A, B], 32, True)
    for _ in range(10):                             # 팔이 화면에 있다 → 말이 하나 더 보인다
        r.observe([A, B, (A[0] + 40, A[1])], 32, False)
    for _ in range(10):                             # 격자 맞춤 부족
        r.observe([], 26, True)
    snap, _ = r.build()
    assert len(snap.pieces) == 2
    assert r.rejected == {"arm": 10, "refit": 10}


def test_window_keeps_only_recent_frames():
    """오래전에 치운 말은 남지 않는다 (WINDOW 15)."""
    r = rec()
    for _ in range(15):
        r.observe([A, B], 32, True)
    for _ in range(15):
        r.observe([A], 32, True)
    snap, _ = r.build()
    assert [p.square for p in snap.pieces] == ["c3"]


def test_too_few_frames_gives_no_snapshot():
    r = rec()
    for _ in range(4):
        r.observe([A], 32, True)
    snap, why = r.build()
    assert snap is None and "4" in why


def test_unknown_arm_is_recorded():
    r = rec()
    for _ in range(8):
        r.observe([A], 32, None)
    snap, _ = r.build()
    assert snap.arm_check == "unknown"


def test_two_close_pieces_stay_separate():
    """이웃 칸 말 둘 (중심 간격 33.6 mm) 이 하나로 합쳐지지 않는다."""
    r = rec()
    nb = (A[0] + CELL, A[1])
    for k in range(10):
        r.observe([nb, A] if k % 2 else [A, nb], 32, True)
    snap, _ = r.build()
    assert len(snap.pieces) == 2


def test_mark_picked_moves_source_to_held_and_roundtrip(tmp_path):
    r = rec()
    for _ in range(10):
        r.observe([A, B, C], 32, True)
    snap, _ = r.build(source_mm=(A[0] + 3, A[1]), destination_mm=(4.5 * CELL, 4.5 * CELL))
    held = snap.mark_picked()
    assert held.square == "c3"
    assert {p.square for p in snap.obstacles()} == {"f3", "d7"}
    back = Snapshot.load(snap.save(tmp_path))
    assert back.held.square == "c3"
    assert [p.square for p in back.pieces] == [p.square for p in snap.pieces]
    assert back.destination_mm == pytest.approx((4.5 * CELL, 4.5 * CELL), abs=0.1)


def test_missing_source_is_noted():
    r = rec()
    for _ in range(10):
        r.observe([B], 32, True)
    snap, _ = r.build(source_mm=A)
    assert any("선택한 물체" in n for n in snap.notes)
    assert snap.mark_picked() is None
    assert any("못 찾음" in n for n in snap.notes)
