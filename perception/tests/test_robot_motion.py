"""집기·놓기 동작 순서 시험 (tools/robot_exec.py, tools/place_calib.py).

ROS 도 팔도 쓰지 않는다. 드라이버의 실측 성질을 흉내 낸 가짜 팔에 진짜 코드를 돌린다:
    - 닿지 않는 목표는 무시한다 (팔이 아예 움직이지 않는다)
    - 보드면(또는 말) 아래로는 못 내려간다
시간은 가짜 시계로 흘려서 시험이 순식간에 끝난다.

2026-10-01 요구 (사용자):
    1. pick 할 때 수직으로 들어올린 후 대기
    2. place 후 그리퍼 벌리고 수직으로 들어올린 후 팔 이동
    3. pick·place 때 내려가는 속도가 너무 느림 (집기 47초, 놓기 54초)
"""
from __future__ import annotations

import math
import pathlib
import sys
import time

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

import place_calib  # noqa: E402
import robot_exec  # noqa: E402
from board_robot_calib import Robot  # noqa: E402
from place_calib import (GRIP_CLOSED, GRIP_RELEASE, REACH_Z_MAX, Z_PREGRASP,  # noqa: E402
                         lift_height)

PLANE = 0.1401          # 보드면 (플랜지 z)
PIECE_W = 0.0267        # 물고 있을 때 실제 그리퍼 폭


class Clock:
    def __init__(self) -> None:
        self.t = 1000.0

    def now(self) -> float:
        return self.t

    def sleep(self, dt: float) -> None:
        self.t += max(dt, 1e-4)


def true_z_max(x: float, y: float) -> float:
    """가짜 팔의 실제 도달 한계. 반경 335mm 안쪽은 245mm (260mm 는 못 간다 — 09-29 실측)."""
    r = math.hypot(x, y) * 1000.0
    rs, zs = zip(*REACH_Z_MAX)
    z = 245.0 if r <= rs[0] else float(__import__("numpy").interp(r, rs, zs))
    return z / 1000.0


class FakeRobot(Robot):
    def __init__(self, clock: Clock, start=(0.25, 0.0, 0.2376), floor=PLANE) -> None:
        self.clock = clock
        self.rclpy = self
        self.node = None
        self.stop_event = None
        self._last_cmd = None
        self.pos = list(start)
        self.grip_cmd = 0.055
        self.floor = floor              # 이 아래로는 못 내려간다 (보드면 또는 말 윗면)
        self.holding = False
        self.cmds: list[tuple] = []     # (t, x, y, z, grip) 보낸 명령
        self.path: list[tuple] = []     # (t, x, y, z, grip) 실제 위치

    # rclpy 흉내
    def spin_once(self, node, timeout_sec: float = 0.0) -> None:
        self.clock.sleep(timeout_sec)

    def xyz(self):
        return tuple(self.pos)

    def _publish(self, x, y, z, yaw, gripper) -> None:
        self._last_cmd = (x, y, z, yaw, gripper)
        self.cmds.append((self.clock.now(), x, y, z, gripper))
        self.grip_cmd = gripper
        if z <= true_z_max(x, y):                    # 닿지 않는 목표는 무시
            self.pos = [x, y, max(z, self.floor)]
        self.path.append((self.clock.now(), *self.pos, gripper))

    def width(self) -> float:
        if self.holding and self.grip_cmd < PIECE_W:
            return PIECE_W
        return self.grip_cmd


@pytest.fixture
def sim(monkeypatch):
    clock = Clock()
    monkeypatch.setattr(time, "monotonic", clock.now)
    monkeypatch.setattr(time, "sleep", clock.sleep)
    robots = []

    def make(cls=None, **kw):
        r = (cls or FakeRobot)(clock, **kw)
        robots.append(r)
        return r

    monkeypatch.setattr(place_calib, "gripper_width", lambda robot, timeout=2.0: robot.width())
    monkeypatch.setattr(robot_exec, "gripper_width", lambda robot, timeout=2.0: robot.width())
    return make


def test_lift_height_is_reachable_everywhere_in_work_area():
    for r_mm in range(180, 381, 10):
        x, y = r_mm / 1000.0, 0.0
        assert lift_height(x, y) <= true_z_max(x, y) + 1e-9, r_mm
        assert lift_height(x, y) <= Z_PREGRASP
    assert lift_height(0.252, 0.013) == Z_PREGRASP      # 09-29 집은 자리: 이동 높이 그대로


def test_pick_lifts_vertically_and_waits(sim):
    """1. 집은 뒤 그 xy 에서 수직으로 들어 그대로 멈춰 있어야 한다."""
    robot = sim()
    x, y = 0.2513, 0.0129
    robot_exec.pick_at.__globals__["check_holding"] = lambda r, g: True
    robot.holding = True
    robot_exec.pick_at(robot, x, y, PLANE)
    end = robot.xyz()
    assert end[2] == pytest.approx(lift_height(x, y), abs=0.001)
    assert end[2] - PLANE > 0.09                         # 09-29 에는 0mm 였다
    assert math.hypot(end[0] - x, end[1] - y) < 0.0005
    # 닫은 뒤(그리퍼 명령 17mm)의 경로는 xy 가 움직이지 않는다
    closed = [p for p in robot.path if p[4] == GRIP_CLOSED]
    assert closed
    assert max(math.hypot(p[1] - x, p[2] - y) for p in closed) < 0.0005


def test_place_opens_then_lifts_then_moves(sim):
    """2. 놓은 뒤: 그리퍼를 벌리고 → 수직으로 올린 뒤 → 옆으로 이동."""
    raise_m = robot_exec.GRASP_RAISE
    robot = sim(start=(0.2513, 0.0129, Z_PREGRASP), floor=PLANE + raise_m)   # 늘어진 말 바닥
    robot.holding = True
    robot.grip_cmd = GRIP_CLOSED
    x, y = 0.3191, -0.0218
    robot_exec.place_at(robot, x, y, PLANE, hold_offset=raise_m)
    path = robot.path
    i_open = next(i for i, p in enumerate(path) if p[4] >= GRIP_RELEASE - 1e-9)
    # 다 벌릴 때까지 놓은 높이에 있다
    assert path[i_open][3] == pytest.approx(PLANE + raise_m, abs=0.002)
    after = path[i_open:]
    lift = lift_height(x, y)
    # 목적지 xy 를 벗어나는 순간부터는 들어올린 높이에 있어야 한다 (낮게 옆으로 가지 않는다)
    away = [p for p in after if math.hypot(p[1] - x, p[2] - y) > 0.001]
    assert away, "물러나지 않았다"
    assert min(p[3] for p in away) >= lift - 0.001
    # 그 전(목적지 위)에는 수직으로만 움직였다
    over = after[:after.index(away[0])]
    assert max(math.hypot(p[1] - x, p[2] - y) for p in over) < 0.0005


def test_descent_is_fast(sim):
    """3. 이동 높이에서 보드까지 내려가는 데 예전에는 약 40초 걸렸다."""
    robot = sim(start=(0.30, 0.0, Z_PREGRASP))
    t0 = time.monotonic()
    z, touched = place_calib.lower_until_touch(robot, 0.30, 0.0, Z_PREGRASP, 0.055, PLANE,
                                               fast_speed=place_calib.VERTICAL_SPEED)
    dt = time.monotonic() - t0
    assert z == pytest.approx(PLANE, abs=0.0005)
    assert dt < 12.0, dt
    # 마지막 구간(보드면 15mm 위부터)만 1mm 씩 — 그 위에서는 1mm 계단을 쓰지 않는다
    slow = [c for c in robot.cmds if c[3] < PLANE + place_calib.APPROACH_MARGIN - 1e-6]
    assert 10 <= len(slow) <= 20


def test_descent_without_fast_speed_is_unchanged(sim):
    """교정 CLI 는 fast_speed 를 주지 않는다 → 예전처럼 처음부터 1mm 씩."""
    robot = sim(start=(0.30, 0.0, 0.180))
    place_calib.lower_until_touch(robot, 0.30, 0.0, 0.180, 0.055, PLANE)
    assert len(robot.cmds) == pytest.approx(40, abs=1)


@pytest.mark.parametrize("contact", [PLANE + 0.0075, PLANE + 0.040])
def test_contact_still_detected_and_not_pressed_hard(sim, contact):
    """손으로 넣은 말은 7.5mm 위에서 닿았다. 40mm 는 집게가 말 위에 내려앉은 경우."""
    robot = sim(start=(0.30, 0.0, Z_PREGRASP), floor=contact)
    z, touched = place_calib.lower_until_touch(robot, 0.30, 0.0, Z_PREGRASP, 0.017, PLANE,
                                               fast_speed=place_calib.VERTICAL_SPEED)
    assert touched
    assert z == pytest.approx(contact, abs=0.0005)
    deepest = min(c[3] for c in robot.cmds)
    assert contact - deepest < 0.010, (contact - deepest) * 1000   # 명령이 접촉보다 10mm 넘게 파고들지 않는다


def test_far_target_travel_reaches_it(sim):
    """반경 335mm 밖: 이동 높이 238mm 가 닿지 않아 예전에는 수평 이동이 통째로 무시됐다."""
    robot = sim(start=(0.25, 0.0, Z_PREGRASP))
    x, y = 0.360, 0.080                                   # 반경 369mm
    got = place_calib.travel(robot, x, y, Z_PREGRASP, 0.055, 0.0)
    assert math.hypot(got[0] - x, got[1] - y) < 0.0005
    assert got[2] == pytest.approx(lift_height(x, y), abs=0.001)
    assert got[2] < Z_PREGRASP


def test_pick_and_place_cycle_time(sim):
    robot = sim(start=(0.25, 0.0, Z_PREGRASP))
    robot.holding = True
    t0 = time.monotonic()
    z_grasp = robot_exec.pick_at(robot, 0.2513, 0.0129, PLANE)
    t_pick = time.monotonic() - t0
    robot.floor = z_grasp
    t0 = time.monotonic()
    robot_exec.place_at(robot, 0.3191, -0.0218, PLANE, hold_offset=z_grasp - PLANE)
    t_place = time.monotonic() - t0
    assert t_pick < 20.0, t_pick         # 09-29: 47초
    assert t_place < 20.0, t_place       # 09-29: 54초 (zero 복귀 제외)


# ── 가림막 실험 (2026-10-01): 높이 30 mm 가림막 안에 놓는다 ──────────────────

BARRIER = 0.030
BOARD_Z = 0.0          # 가정: 보드면이 로봇 z 0 (보드면 높이에서 집을 때 손가락 끝 4.3 mm)


def fingertip_above_board(z_flange: float) -> float:
    return z_flange - place_calib.FINGERTIP_FROM_FLANGE - BOARD_Z


def test_pick_grasps_higher(sim):
    robot = sim(start=(0.25, 0.0, Z_PREGRASP))
    robot.holding = True
    z_grasp = robot_exec.pick_at(robot, 0.2513, 0.0129, PLANE, raise_m=0.032)
    assert z_grasp == pytest.approx(PLANE + 0.032, abs=0.0005)
    close = next(c for c in robot.cmds if c[4] == GRIP_CLOSED)
    assert close[3] == pytest.approx(PLANE + 0.032, abs=0.0005)


def test_zero_raise_keeps_old_height(sim):
    robot = sim(start=(0.25, 0.0, Z_PREGRASP))
    robot.holding = True
    assert robot_exec.pick_at(robot, 0.2513, 0.0129, PLANE, raise_m=0.0) == pytest.approx(PLANE, abs=0.0005)


def test_place_fingers_stay_above_barrier(sim):
    """말 바닥이 보드에 닿을 때도, 벌릴 때도, 올라갈 때도 손가락 끝은 가림막 위에 있다."""
    raise_m = robot_exec.GRASP_RAISE
    robot = sim(start=(0.2513, 0.0129, Z_PREGRASP), floor=PLANE + raise_m)
    robot.holding = True
    robot.grip_cmd = GRIP_CLOSED
    robot_exec.place_at(robot, 0.3191, -0.0218, PLANE, hold_offset=raise_m)
    lowest = min(p[3] for p in robot.path)
    assert fingertip_above_board(lowest) >= BARRIER + 0.003, fingertip_above_board(lowest) * 1000
    # 말 바닥은 보드에 닿았다 (공중에서 떨어뜨리지 않는다)
    assert lowest == pytest.approx(PLANE + raise_m, abs=0.0005)


def test_place_never_pushes_below_grasp_height(sim):
    raise_m = robot_exec.GRASP_RAISE
    robot = sim(start=(0.2513, 0.0129, Z_PREGRASP), floor=PLANE + raise_m)
    robot.holding = True
    robot.grip_cmd = GRIP_CLOSED
    robot_exec.place_at(robot, 0.3191, -0.0218, PLANE, hold_offset=raise_m)
    assert min(c[3] for c in robot.cmds) >= PLANE + raise_m - 1e-6


def test_executor_places_at_the_height_it_picked(sim, monkeypatch):
    """집을 때 일찍 닿아(예: 40mm 위) 더 높이 물었으면 놓는 높이도 그만큼 높다."""
    monkeypatch.setattr(robot_exec, "go_zero", lambda robot, grip, **kw: None)
    tf = robot_exec.BoardToRobot(0.0, 1.0, (0.0, 0.0), False)
    ex = robot_exec.Executor(tf, grasp_raise=0.032)
    robot = sim(start=(0.25, 0.0, Z_PREGRASP), floor=PLANE + 0.040)
    robot.holding = True
    monkeypatch.setattr(robot_exec, "load_plane", lambda: PLANE)
    info = ex._do_pick(robot, (251.3, 12.9))
    assert info["grasp_z_mm"] == pytest.approx((PLANE + 0.040) * 1000, abs=0.6)
    robot.cmds.clear()
    ex._do_place(robot, (319.1, -21.8))
    assert min(c[3] for c in robot.cmds) >= PLANE + 0.040 - 1e-6
    assert ex._hold_offset is None


def test_carry_warning_when_too_low(capsys):
    robot_exec.carry_check(0.2376, PLANE + 0.032, "가까운 곳")
    assert "★" not in capsys.readouterr().err
    robot_exec.carry_check(lift_height(0.380, 0.0), PLANE + 0.032, "먼 곳")
    assert "★" in capsys.readouterr().err


# ── 같은 자리에서 yaw 만 바꾸기 (2026-10-22): 회전이 끝나기 전에 반환하면 안 된다 ──────

def quat_from_rpy(roll: float, pitch: float, yaw: float):
    """ZYX(Rz Ry Rx) 오일러 → 쿼터니언 (x, y, z, w). 드라이버의 scipy 'xyz' 와 같은 규약."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


class FakeWristRobot(FakeRobot):
    """yaw 명령을 받으면 lag 뒤에 deg_s 로 손목(관절 6)을 돌린다. 위치는 그대로.
    reachable=False 면 회전 명령을 무시한다 (도달 불가 목표 — 드라이버 실측 성질)."""

    def __init__(self, clock, yaw0=math.pi / 2, lag=0.3, deg_s=40.0, reachable=True,
                 report_pose=True, report_joints=True) -> None:
        super().__init__(clock, start=(0.28, 0.0, 0.205))
        self.yaw = yaw0
        self.yaw_goal, self.cmd_t = yaw0, clock.now()
        self.lag, self.rate = lag, math.radians(deg_s)
        self.reachable = reachable
        self.report_pose, self.report_joints = report_pose, report_joints

    def _publish(self, x, y, z, yaw, gripper) -> None:
        super()._publish(x, y, z, yaw, gripper)
        if self.reachable and abs(yaw - self.yaw_goal) > 1e-9:
            self.yaw_goal, self.cmd_t = yaw, self.clock.now()

    def spin_once(self, node, timeout_sec: float = 0.0) -> None:
        t0 = self.clock.now()
        super().spin_once(node, timeout_sec)
        moving = max(0.0, self.clock.now() - max(t0, self.cmd_t + self.lag))
        step = self.rate * moving
        d = self.yaw_goal - self.yaw
        self.yaw = self.yaw_goal if abs(d) <= step else self.yaw + math.copysign(step, d)

    @property
    def pose(self):
        if not self.report_pose:
            return None
        x, y, z, w = quat_from_rpy(math.pi, 0.0, self.yaw)
        from types import SimpleNamespace
        return SimpleNamespace(orientation=SimpleNamespace(x=x, y=y, z=z, w=w))

    @property
    def joints(self):
        import numpy as np
        # 관절 6 ≈ yaw 변화량 (위에서 내려볼 때)
        return np.array([0, 1.5, -0.9, 0, 1.0, self.yaw]) if self.report_joints else None


@pytest.mark.parametrize("report_joints", [True, False])
def test_yaw_only_move_waits_for_rotation(sim, report_joints):
    """90° → 180° 를 같은 자리에서. 예전에는 위치가 이미 목표라 0.15 초 만에 반환했다.
    관절(/joint_states_single)이 안 들어와도 /end_pose 자세만으로 회전을 기다려야 한다.
    (자세 없이 위치만 있는 경우는 없다 — 둘 다 /end_pose 에서 온다.)"""
    robot = sim(cls=FakeWristRobot, report_joints=report_joints)
    t0 = time.monotonic()
    robot.move(0.28, 0.0, 0.205, math.pi, gripper=0.055)
    dt = time.monotonic() - t0
    assert abs(math.degrees(robot.yaw - math.pi)) < 1.0, math.degrees(robot.yaw)
    assert dt >= 0.3 + 90 / 40.0 - 0.05, dt


def test_unreachable_rotation_does_not_hang(sim):
    """펌웨어가 회전 명령을 무시하면 1.5 초 기다린 뒤 반환한다 (timeout 60 초까지 가지 않는다)."""
    robot = sim(cls=FakeWristRobot, reachable=False)
    t0 = time.monotonic()
    robot.move(0.28, 0.0, 0.205, math.pi, gripper=0.055)
    dt = time.monotonic() - t0
    assert 1.5 <= dt < 3.0, dt
    assert robot.yaw == pytest.approx(math.pi / 2)


def test_rot_err_matches_driver_quaternion():
    """/end_pose 쿼터니언(scipy 'xyz')과 kinematics.rpy_matrix 가 같은 규약인지."""
    import kinematics as K
    for yaw in (0.0, math.pi / 2, math.pi, -2.0):
        R = K.quat_matrix(*quat_from_rpy(math.pi, 0.0, yaw))
        assert K.rot_angle_deg(R, K.rpy_matrix(math.pi, 0.0, yaw)) < 1e-6
    assert K.rot_angle_deg(K.rpy_matrix(math.pi, 0, 0.0), K.rpy_matrix(math.pi, 0, math.radians(10))) == pytest.approx(10.0)
