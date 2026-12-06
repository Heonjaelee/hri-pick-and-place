"""경로 계획기 1단계 실행 (robot_exec.pick_planned / place_planned / Executor plan 모드).
가짜 팔(test_robot_motion.FakeRobot)에 진짜 코드를 돌린다. 로봇·ROS 없음."""
from __future__ import annotations

import math
import pathlib
import sys

import numpy as np
import pytest

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

import kinematics as K  # noqa: E402
import planner as P  # noqa: E402
import robot_exec  # noqa: E402
from perception.tests.test_robot_motion import PLANE, FakeRobot, sim  # noqa: E402,F401
from place_calib import GRIP_CLOSED, GRIP_RELEASE, ZERO_XYZ  # noqa: E402
from selection_bridge import HOLDING, SelectionBridge  # noqa: E402
from workspace import WorkspaceRecorder  # noqa: E402

RAISE = robot_exec.GRASP_RAISE
GRASP_Z = (PLANE + RAISE) * 1000.0
G = P.PIECE_H - (GRASP_Z - P.FINGERTIP - P.BOARD_Z)


class FakeJointRobot(FakeRobot):
    """관절도 알려 주는 가짜 팔. 영점에서 출발하고, 그 뒤로는 마지막 명령 yaw 로 IK."""

    def __init__(self, clock, **kw) -> None:
        super().__init__(clock, start=ZERO_XYZ, **kw)
        self._cmds_yaw: list[tuple] = []     # (t, x, y, z, yaw)


    def joint_q(self):
        if self._q is not None:
            return self._q
        if math.dist(self.pos, ZERO_XYZ) < 1e-6:
            return np.zeros(6)
        yaw = self._last_cmd[3]
        q, ok = P.ik_top_down(*(v * 1000.0 for v in self.pos), yaw)
        return q

    _q = None
    joint_cmds: list = []

    def _publish(self, x, y, z, yaw, gripper) -> None:
        self._q = None                       # /pos_cmd 를 받으면 관절은 IK 로 다시 본다
        super()._publish(x, y, z, yaw, gripper)
        self._cmds_yaw.append((self.clock.now(), x, y, z, yaw))

    def _publish_joints(self, q, gripper, speed) -> None:
        """관절 명령을 바로 따른다 (드라이버의 3.14 환산은 되돌려 받는다)."""
        q = np.asarray(q, float) / self.DRIVER_RAD
        self._q = q
        self.joint_cmds = self.joint_cmds + [q]
        self.pos = list(K.fk(q)[:3, 3] / 1000.0)
        self.grip_cmd = gripper
        self.path.append((self.clock.now(), *self.pos, gripper))


def _plans(pieces=(), src=(280.0, 0.0), dst=(280.0, 80.0)):
    pl = P.Planner(list(pieces), GRASP_Z, G)
    pick = pl.plan_pick(src, np.zeros(6), None, None)
    h = pick.waypoints[-1]
    place = pl.plan_place(dst, h.q, h.xyz, h.yaw)
    assert pick.ok and place.ok
    return pick, place


def test_pick_and_place_follow_the_plan(sim):
    robot = sim(cls=FakeJointRobot)
    robot.holding = True
    pick, place = _plans()
    z_at = robot_exec.pick_planned(robot, pick)
    assert z_at == pytest.approx(GRASP_Z / 1000.0, abs=0.0005)
    # 접근·하강·닫기는 계획 yaw 로
    yaws = {round(c[4], 6) for c in robot._cmds_yaw}
    assert round(pick.yaw, 6) in yaws
    assert robot.xyz()[2] == pytest.approx(pick.after_z / 1000.0, abs=0.001)    # 근접 경계에서 대기
    # 자유 구간은 관절 스트리밍: 명령마다 관절이 1.5° 넘게 뛰지 않고, 계획한 관절 직선 위에 있다
    js = np.array(robot.joint_cmds)
    assert len(js) > 10
    assert np.max(np.abs(np.degrees(np.diff(js, axis=0)))) < 1.5
    qb = pick.waypoints[0].q
    d = qb / np.linalg.norm(qb)
    off_line = [np.linalg.norm(q - (q @ d) * d) for q in js]
    assert max(np.degrees(off_line)) < 1e-6
    assert robot.xyz()[:2] == pytest.approx((0.28, 0.0), abs=0.0005)
    robot.floor = z_at
    reached = robot_exec.place_planned(robot, place, PLANE, z_at - PLANE)
    assert reached == pytest.approx((280.0, 80.0), abs=0.5)
    assert robot.xyz()[2] == pytest.approx(P.AFTER_PLACE / 1000.0, abs=0.001)
    assert robot.grip_cmd == pytest.approx(GRIP_RELEASE)


def test_pick_touching_early_does_not_close(sim):
    """손가락 끝이 말 꼭대기(48 mm)에 얹힘 = 플랜지 183.8 mm, 집는 높이보다 약 12 mm 위.
    빗나가 말 위에 올라탔다 → 닫지 않고 올라와 실패."""
    robot = sim(cls=FakeJointRobot, floor=(P.BOARD_Z + P.PIECE_H + P.FINGERTIP) / 1000.0)
    pick, _ = _plans()
    with pytest.raises(RuntimeError, match="올라탔다"):
        robot_exec.pick_planned(robot, pick)
    assert all(c[4] != GRIP_CLOSED for c in robot.cmds)
    assert robot.xyz()[2] == pytest.approx(pick.approach_z / 1000.0, abs=0.001)


def test_place_blocked_keeps_holding(sim):
    """놓는 높이보다 10 mm 위에서 막힘 = 목적지에 무언가 있다 → 벌리지 않고 들고 올라온다."""
    robot = sim(cls=FakeJointRobot)
    robot.holding = True
    pick, place = _plans()
    z_at = robot_exec.pick_planned(robot, pick)
    robot.floor = z_at + 0.010
    n = len(robot.cmds)
    with pytest.raises(robot_exec.HoldingFailure):
        robot_exec.place_planned(robot, place, PLANE, z_at - PLANE)
    assert all(c[4] == GRIP_CLOSED for c in robot.cmds[n:])
    assert robot.xyz()[2] == pytest.approx(place.approach_z / 1000.0, abs=0.001)


def _snapshot(board_pieces, src, dst):
    r = WorkspaceRecorder(269.0, 48.0)
    for _ in range(10):
        r.observe(board_pieces, 32, True)
    snap, _ = r.build(src, dst)
    return snap


def test_executor_plan_mode(sim, monkeypatch):
    monkeypatch.setattr(robot_exec, "go_zero", lambda robot, grip, **kw: None)
    monkeypatch.setattr(robot_exec, "load_plane", lambda: PLANE)
    tf = robot_exec.BoardToRobot(0.0, 1.0, (150.0, -60.0), False)   # 보드 (130, 60) → 로봇 (280, 0)
    ex = robot_exec.Executor(tf, grasp_raise=RAISE, plan=True)
    robot = sim(cls=FakeJointRobot)
    robot.holding = True
    src, dst, other = (130.0, 60.0), (130.0, 140.0), (130.0 + 33.6, 60.0)
    # 스냅샷 없으면 집지 않는다
    with pytest.raises(RuntimeError, match="스냅샷"):
        ex._do_pick(robot, src)
    ex.set_workspace(_snapshot([src, other], src, dst))
    info = ex._do_pick(robot, src)
    assert info["plan"]["ok"] and ex.workspace.held is not None
    # 이웃(+x) 이 있으니 손가락 축은 x 와 직각에 가깝다
    axis = (info["plan"]["yaw_deg"] - 90.0) % 180.0
    assert min(abs(axis - 0), abs(axis - 180)) >= 60.0
    robot.floor = PLANE + RAISE
    info = ex._do_place(robot, dst)
    assert info["placed_robot_mm"] == pytest.approx([280.0, 80.0], abs=0.5)
    assert ex.workspace is None and ex._hold_offset is None


def test_bridge_returns_to_holding_when_place_fails_holding():
    b = SelectionBridge((1280, 720), board_mm=269.0)
    b.state = HOLDING
    b.destination = object()
    b.robot_finished("place", "fail", {"error": "목적지에 무언가 있다", "holding": True})
    assert b.state == HOLDING and b.destination is None


# ── 말을 든 채 이웃 옆·위 지나가기 (2026-11-03) ─────────────────────────────────

def _held_piece_gap_mm(path, neighbor, z_grasp):
    """실제로 보낸 경로에서, 들고 있는 말과 이웃 말의 최소 간격 (계획기와 별개의 원기둥 계산)."""
    worst = math.inf
    for _, x, y, z, grip in path:
        if grip != GRIP_CLOSED or z <= z_grasp + 1e-4:
            continue
        horiz = math.hypot(x * 1000 - neighbor[0], y * 1000 - neighbor[1]) - P.PIECE_D
        above = (z - z_grasp) * 1000 - P.PIECE_H
        worst = min(worst, max(horiz, above))
    return worst


@pytest.mark.parametrize("src,dst,nb,route", [
    ((280.0, 0.0), (280.0, 80.0), (280.0, -33.6), "direct"),   # 이웃 옆에서 출발
    ((280.0, 0.0), (280.0, 80.0), (313.6, 80.0), "direct"),    # 이웃 옆에 놓기
    ((250.0, -65.0), (250.0, 65.0), (250.0, 0.0), "raised"),   # 이웃 위로 넘어가기
])
def test_sent_path_keeps_held_piece_clear_of_neighbor(sim, src, dst, nb, route):
    robot = sim(cls=FakeJointRobot)
    robot.holding = True
    pick, place = _plans([nb], src, dst)
    assert place.route == route
    z_at = robot_exec.pick_planned(robot, pick)
    robot.floor = z_at
    robot_exec.place_planned(robot, place, PLANE, z_at - PLANE)
    assert _held_piece_gap_mm(robot.path, nb, z_at) >= P.CLEAR_MM
