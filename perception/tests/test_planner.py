"""경로 계획기 (tools/planner.py). 로봇 없이 계산만 본다. 좌표는 로봇 mm."""
from __future__ import annotations

import math
import pathlib
import sys

import numpy as np
import pytest

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))

import kinematics as K  # noqa: E402
import planner as P  # noqa: E402

Z0 = np.zeros(6)
X0 = tuple(K.fk(Z0)[:3, 3])
CELL = 269.0 / 8
GRASP_Z = 171.8            # g = 12 mm
SRC = np.array([280.0, 0.0])


def finger_axis_deg(plan) -> float:
    """손가락이 벌어지는 축의 방향 (0~180°)."""
    return (math.degrees(plan.yaw) - 90.0) % 180.0


def axis_angle_to(plan, direction_deg) -> float:
    d = abs(finger_axis_deg(plan) - direction_deg % 180.0) % 180.0
    return min(d, 180.0 - d)


def pick(neighbors, src=SRC):
    return P.Planner(neighbors, GRASP_Z, 12.0).plan_pick(src, Z0, X0, 0.0)


# ── 형상 ────────────────────────────────────────────────────────────────

def test_clearance_cylinder_and_board():
    piece = np.array([[0.0, 0.0]])
    above = np.array([[0.0, 0.0, P.PIECE_H + 10.0]])
    beside = np.array([[P.PIECE_D / 2 + 7.0, 0.0, 20.0]])
    inside = np.array([[0.0, 0.0, 20.0]])
    assert P.clearance(above, piece, board=False)[0] == pytest.approx(10.0)
    assert P.clearance(beside, piece, board=False)[0] == pytest.approx(7.0)
    assert P.clearance(inside, piece, board=False)[0] < 0
    assert P.clearance(np.array([[500.0, 0.0, 4.0]]), piece)[0] == pytest.approx(4.0)


def test_finger_geometry_from_urdf():
    """손가락 끝 = 플랜지 아래 135.8 mm, 벌린 폭만큼 안쪽 면이 떨어진다."""
    pts = P.gripper_points(40.0)
    tip = pts[pts[:, 2] > 135.0]
    assert tip[:, 2].max() == pytest.approx(P.FINGERTIP, abs=0.01)
    inner = np.abs(tip[:, 1]).min()
    assert inner == pytest.approx(20.0, abs=0.01)
    # 끝 단면: 벌어지는 축(y) 두께 약 7.5 mm, 옆(x) 폭 약 24 mm
    one = tip[tip[:, 1] < 0]
    assert one[:, 1].max() - one[:, 1].min() == pytest.approx(7.5, abs=0.1)
    assert one[:, 0].max() - one[:, 0].min() == pytest.approx(24.4, abs=0.1)


def test_finger_axis_follows_yaw():
    """yaw 에서 손가락 축 = (sin yaw, -cos yaw)."""
    for yaw in (math.pi / 2, math.pi, 0.3):
        T = P.tool_T(0, 0, 200, yaw)
        y_axis = T[:3, 1]
        assert y_axis[:2] == pytest.approx([math.sin(yaw), -math.cos(yaw)], abs=1e-9)


# ── 접근 방향 ────────────────────────────────────────────────────────────

def test_empty_board_takes_comfortable_yaw():
    p = pick([])
    assert p.ok and p.route == "direct"
    assert abs(math.degrees(P.wrap(p.yaw - K.comfortable_yaw(*SRC)))) % 180 < 1e-6   # 관절 6 ≈ 0
    assert abs(math.degrees(p.waypoints[-1].q[5])) < 1.0
    assert p.approach_z == P.APPROACH_EMPTY and p.after_z == P.APPROACH_HOLD
    assert p.waypoints[-2].kind == "descend" and p.waypoints[-2].xyz[2] == GRASP_Z


@pytest.mark.parametrize("direction_deg", [0, 90, 45])
def test_one_neighbor_turns_fingers_away(direction_deg):
    """이웃 칸 말 하나: 손가락 축이 이웃 방향과 거의 직각이 된다."""
    t = math.radians(direction_deg)
    nb = [(SRC[0] + CELL * math.cos(t), SRC[1] + CELL * math.sin(t))]
    p = pick(nb)
    assert p.ok
    assert axis_angle_to(p, direction_deg) >= 60.0, finger_axis_deg(p)
    assert p.min_clear_mm >= P.CLEAR_MM
    assert p.after_z == P.APPROACH_HOLD               # 이웃이 있어도 필요 없으면 올리지 않는다 (2026-11-03)


def test_four_sides_blocked_is_refused():
    nb = [(SRC[0] + CELL, 0), (SRC[0] - CELL, 0), (SRC[0], CELL), (SRC[0], -CELL)]
    p = pick(nb)
    assert not p.ok and "방향" in p.reason


def test_out_of_reach_is_refused():
    p = pick([], src=np.array([520.0, 0.0]))
    assert not p.ok


# ── 놓기·경로 ────────────────────────────────────────────────────────────

def _hold(pl, src):
    pk = pl.plan_pick(src, Z0, X0, 0.0)
    assert pk.ok
    h = pk.waypoints[-1]
    return h.q, h.xyz, h.yaw


def test_place_on_empty_board_is_direct_and_returns_to_zero():
    pl = P.Planner([], GRASP_Z, 12.0)
    q, xyz, yaw = _hold(pl, SRC)
    p = pl.plan_place((280.0, 80.0), q, xyz, yaw)
    assert p.ok and p.route == "direct"
    kinds = [w.kind for w in p.waypoints]
    assert kinds == ["free", "descend", "vertical", "zero"]
    assert p.waypoints[2].xyz[2] == P.AFTER_PLACE
    assert p.max_tilt_deg <= P.TILT_MAX_DEG


def test_piece_in_the_way_is_flown_over():
    """출발·도착 근처는 비었지만 한가운데 말이 있다 → 190 mm 로는 들고 있는 말이 걸려 들어 올려 간다."""
    pl = P.Planner([(250.0, 0.0)], GRASP_Z, 12.0)
    q, xyz, yaw = _hold(pl, np.array([250.0, -65.0]))
    assert xyz[2] == P.APPROACH_HOLD
    direct = pl._free_clear(q, P.ik_top_down(250.0, 65.0, P.APPROACH_HOLD, yaw)[0],
                            P.HELD_W_MM, True)[0]
    assert direct < P.CLEAR_MM                       # 곧장 가면 걸린다
    p = pl.plan_place((250.0, 65.0), q, xyz, yaw)
    assert p.ok and p.route in ("raised", "side")
    assert p.min_clear_mm >= P.CLEAR_MM
    # 넘는 데 필요한 만큼만 든다: 집는 높이 + 말 높이 + 여유
    assert p.waypoints[0].kind == "vertical"
    assert p.waypoints[0].xyz[2] == math.ceil(GRASP_Z + P.PIECE_H + P.CLEAR_MM)


def test_place_next_to_neighbor_stays_low_when_path_is_clear():
    """목적지 옆에 이웃이 있어도 지나갈 길이 비었으면 190 mm 로 간다 (관절 5 여유가 더 크다)."""
    nb = (280.0 + CELL, 80.0)
    pl = P.Planner([nb], GRASP_Z, 12.0)
    q, xyz, yaw = _hold(pl, SRC)
    p = pl.plan_place((280.0, 80.0), q, xyz, yaw)
    assert p.ok and p.route == "direct" and p.approach_z == P.APPROACH_HOLD
    assert p.min_clear_mm >= P.CLEAR_MM
    low = K.limit_margin_deg(p.waypoints[0].q).min()
    high = K.limit_margin_deg(P.ik_top_down(280.0, 80.0, 225.0, p.yaw)[0]).min()
    assert low > high + 5.0


def test_held_piece_passes_beside_neighbor_with_clearance():
    """말을 든 채 이웃 꼭대기보다 낮게 지나가는 경로 전체가 여유를 지킨다 (들고 있는 말 포함)."""
    nb = (280.0, -CELL)
    pl = P.Planner([nb], GRASP_Z, 12.0)
    q, xyz, yaw = _hold(pl, SRC)
    p = pl.plan_place((280.0, 80.0), q, xyz, yaw)
    assert p.ok and p.route == "direct"
    clear, _, _ = pl._free_clear(q, p.waypoints[0].q, P.HELD_W_MM, True)
    assert clear >= P.CLEAR_MM


def test_tilt_limit_is_respected():
    """관절 5 만 30° 더 굽히면 그리퍼가 30° 기운다 → 들고 있으면 거부, 빈손이면 허용."""
    pl = P.Planner([], GRASP_Z, 12.0)
    qa, ok = P.ik_top_down(250.0, 0.0, 225.0, math.pi)
    assert ok
    qb = qa.copy()
    qb[4] -= math.radians(30.0)
    clear, tilt, _ = pl._free_clear(qa, qb, P.HELD_W_MM, True)
    assert tilt == pytest.approx(30.0, abs=0.5)
    assert not pl._ok(clear, tilt, held=True)
    assert pl._ok(clear, tilt, held=False)
