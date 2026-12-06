#!/usr/bin/env python3
"""헤드셋에서 확정한 선택을 로봇 동작으로 옮긴다.

selection_bridge 가 내놓는 Command 는 출발·목적지를 **보드 mm** 로 준다.
여기서 그것을 로봇 좌표로 바꾸고, place_calib 의 검증된 동작 원시함수로 집고 놓는다.

동작 원시함수(travel, lower_until_touch, open_gently, go_zero, check_holding,
check_reach)는 place_calib 에서 그대로 가져온다. 거기에 이미 들어 있는 것:
말을 끌지 않는 이동, 보드를 누르지 않는 접촉 감지, 집기 실패 검출,
말을 치지 않는 개방, 도달 범위 거부.

    # 보드 좌표로 직접 (헤드셋 없이 시험)
    python tools/robot_exec.py --src 100 150 --dst 50 80
    # 화면에 어디로 가는지만 보고 움직이지 않는다
    python tools/robot_exec.py --src 100 150 --dst 50 80 --dry
    # selections.jsonl 의 마지막 명령을 실행
    python tools/robot_exec.py --from-log
"""
from __future__ import annotations

import argparse
import json
import math
import pathlib
import sys
import threading
import time

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

from board_robot_calib import Robot, StopRequested, TOP_DOWN_RPY
from place_calib import (GRIP_CLOSED, GRIP_OPEN, GRIP_RELEASE, SAFE_RADIUS,
                         FINGERTIP_FROM_FLANGE,
                         gripper_width, lift_height, vertical, vertical_speed,
                         TCP_OFFSET, Z_PREGRASP, ZERO_XYZ, check_holding, check_reach,
                         go_zero, load_plane, lower_until_touch, open_gently,
                         travel, wait_pose)

# 놓은 뒤 이만큼도 못 올라가면 말 윗부분이 아직 집게 사이에 있다 (말은 TCP 보다
# 30mm 넘게 솟아 있다). 그때만 집게를 더 벌려 말 주위로 빠져나간다.
MIN_CLEAR = 0.050

# 말을 보드면 높이보다 이만큼 위에서 집는다 (2026-10-01, 가림막 실험).
# 높이 30 mm 가림막 안에 놓으려면, 말 바닥이 보드에 닿았을 때 손가락 끝이 가림막보다
# 위에 있어야 한다. 보드면 높이에서 집으면 손가락 끝이 보드 위 약 4 mm 라서
# 32 mm 올리면 약 36 mm — 가림막 위 약 6 mm. 말(48 mm)의 윗부분 약 12 mm 를 문다.
# 말은 그만큼 집게 아래로 늘어지므로 놓는 높이도 같이 올라간다 (place_at 의 hold_offset).
GRASP_RAISE = 0.032
PIECE_HEIGHT = 0.048          # 들고 지나갈 때 걸릴 수 있는 가장 높은 것 (서 있는 말)
CARRY_MARGIN = 0.005

CALIB_PATH = ROOT / "config/board_to_robot.yaml"
LOG_PATH = ROOT / "results/selections.jsonl"


# 단계 사이 정지(_guard)와 루프 안 정지(Robot.stop_check)를 한 예외로 받는다.
Aborted = StopRequested


# ── 보드 mm → 로봇 mm ────────────────────────────────────────────────────

class BoardToRobot:
    """place_calib fit 이 저장한 닮음변환.

        robot_xy_mm = scale * R @ board_xy_mm + translation

    R 은 저장된 회전각으로 만들되, reflection 이 true 면 거울 반전을 곱한다.
    영상 y축이 아래로 향해서 보드 좌표계와 로봇 좌표계의 손대칭이 반대이기
    때문이고, 이걸 빼먹으면 좌우가 뒤집힌 곳으로 팔이 간다.
    """

    def __init__(self, rotation_deg: float, scale: float, translation_mm,
                 reflection: bool, meta: dict | None = None) -> None:
        th = math.radians(rotation_deg)
        R = np.array([[math.cos(th), -math.sin(th)],
                      [math.sin(th), math.cos(th)]], float)
        if reflection:
            R = R @ np.diag([1.0, -1.0])
        self.R = R
        self.scale = float(scale)
        self.t = np.array(translation_mm, float)
        self.meta = meta or {}

    @classmethod
    def load(cls, path: pathlib.Path = CALIB_PATH, allow_stale: bool = False):
        import yaml
        if not path.exists():
            raise FileNotFoundError(f"교정 파일이 없다: {path}")
        d = yaml.safe_load(path.read_text())
        status = d.get("status")
        if status != "measured" and not allow_stale:
            raise RuntimeError(
                f"교정 파일의 status 가 '{status}' 다. 이 값으로 로봇을 움직이면 안 된다.\n"
                f"  {path}\n"
                f"  place_calib.py 로 점을 다시 모아 fit 하거나, 시험 목적이면 --allow-stale 을 줄 것.")
        return cls(d["rotation_deg"], d["scale"], d["translation_mm"],
                   bool(d.get("reflection", False)),
                   {"status": status, "date": d.get("date"),
                    "residual_mm": d.get("residual_mm"),
                    "board_mm": d.get("board_mm")})

    def robot_mm(self, board_mm) -> tuple[float, float]:
        v = self.scale * (self.R @ np.asarray(board_mm, float)) + self.t
        return float(v[0]), float(v[1])

    def check(self, board_mm, label: str) -> tuple[float, float]:
        x, y = self.robot_mm(board_mm)
        print(f"  {label}: 보드({board_mm[0]:6.1f},{board_mm[1]:6.1f}) mm "
              f"→ 로봇({x:6.1f},{y:6.1f}) mm  반경 {math.hypot(x, y):.0f} mm")
        if not check_reach(x, y):
            raise ValueError(f"{label} 가 작업 범위 밖이다")
        return x, y


# ── 동작 ────────────────────────────────────────────────────────────────

def _guard(abort: threading.Event | None) -> None:
    if abort is not None and abort.is_set():
        raise Aborted()


def carry_check(lift_z: float, grasp_z: float, where: str) -> float:
    """들고 지나갈 때 말 바닥이 보드 위 몇 m 인지. 서 있는 말에 걸릴 높이면 경고한다.

    말 바닥은 집은 순간 보드에 있었으므로, 플랜지가 lift_z 일 때 보드 위 lift_z - grasp_z.
    """
    clear = lift_z - grasp_z
    if clear < PIECE_HEIGHT + CARRY_MARGIN:
        print(f"    ★ {where}: 들고 이동할 때 말 바닥이 보드 위 {clear*1000:.0f} mm — "
              f"서 있는 말({PIECE_HEIGHT*1000:.0f} mm)에 걸릴 수 있다. 경로에 말을 두지 말 것.",
              file=sys.stderr)
    return clear


def pick_at(robot: Robot, x_m: float, y_m: float, z_board: float,
            speed: float = 0.0, abort: threading.Event | None = None,
            raise_m: float = GRASP_RAISE) -> float:
    """벌린 채 내려가 감싸고, 그 높이에서 닫고, 수직으로 들어 그 자리에서 대기한다.

    보드면보다 raise_m 위에서 집는다 (GRASP_RAISE 참고). 집은 높이(플랜지 m)를 돌려준다 —
    놓을 때 말 바닥이 보드에 닿는 높이가 바로 이 높이다.
    """
    yaw = TOP_DOWN_RPY[2]
    vs = vertical_speed(speed)
    lift = lift_height(x_m, y_m)
    floor = z_board + raise_m
    _guard(abort)
    print(f"  [집기] ({x_m*1000:.0f}, {y_m*1000:.0f}) mm  집는 높이 {floor*1000:.1f} mm "
          f"(보드면 +{raise_m*1000:.0f}), 들어올릴 높이 {lift*1000:.1f} mm")
    travel(robot, x_m, y_m, Z_PREGRASP, GRIP_OPEN, speed)
    _guard(abort)
    z_at, touched = lower_until_touch(robot, x_m, y_m, Z_PREGRASP, GRIP_OPEN, floor,
                                      fast_speed=vs)
    if touched:
        print(f"    {z_at*1000:.1f} mm 에서 닿았다. 그 높이에서 집는다.")
    print(f"    손가락 끝 로봇 z {(z_at - FINGERTIP_FROM_FLANGE)*1000:.1f} mm "
          f"(보드면 높이에서 집을 때보다 {(z_at - z_board)*1000:.0f} mm 위)")
    robot._publish(x_m, y_m, z_at, yaw, GRIP_CLOSED)
    time.sleep(2.0)
    _guard(abort)
    if not check_holding(robot, GRIP_CLOSED):
        vertical(robot, lift, GRIP_CLOSED, vs)
        raise RuntimeError("집기 실패 — 그 자리에 말이 없거나 빗나갔다")
    got = vertical(robot, lift, GRIP_CLOSED, vs)
    print(f"    들어올림 {got[2]*1000:.1f} mm (집은 높이 위로 {(got[2]-z_at)*1000:.0f} mm, "
          f"말 바닥이 보드 위 {(got[2]-z_at)*1000:.0f} mm)"
          + ("  ← 목표보다 낮다" if got[2] < lift - 0.003 else ""))
    carry_check(got[2], z_at, "출발")
    return float(z_at)


def place_at(robot: Robot, x_m: float, y_m: float, z_board: float,
             stage_xy=(0.25, 0.0), speed: float = 0.0,
             abort: threading.Event | None = None,
             hold_offset: float = GRASP_RAISE) -> tuple[float, float]:
    """내려놓고 → 집게를 조금씩 벌리고 → 수직으로 올린 뒤 → 옆으로 물러난다.
    실제 놓인 좌표를 돌려준다.

    hold_offset: 집은 높이 - 보드면. 말이 그만큼 집게 아래로 늘어져 있으므로
    보드면 + hold_offset 에서 말 바닥이 보드에 닿는다. 더 내리지 않는다.
    """
    yaw = TOP_DOWN_RPY[2]
    vs = vertical_speed(speed)
    floor = z_board + hold_offset
    _guard(abort)
    print(f"  [놓기] ({x_m*1000:.0f}, {y_m*1000:.0f}) mm  놓는 높이 {floor*1000:.1f} mm "
          f"(보드면 +{hold_offset*1000:.0f})")
    if not check_holding(robot, GRIP_CLOSED):
        raise RuntimeError("물고 있는 말이 없다")
    cur = robot.xyz()
    if cur is not None:
        carry_check(min(lift_height(cur[0], cur[1]), lift_height(x_m, y_m)), floor, "목적지로 이동")
    travel(robot, x_m, y_m, Z_PREGRASP, GRIP_CLOSED, speed)
    _guard(abort)
    z_rel, touched = lower_until_touch(robot, x_m, y_m, Z_PREGRASP, GRIP_CLOSED, floor,
                                       fast_speed=vs)
    at = robot.xyz()
    reached = (at[0] * 1000.0, at[1] * 1000.0) if at else (x_m * 1000.0, y_m * 1000.0)
    print(f"    놓는 높이 {z_rel*1000:.1f} mm, 실제 ({reached[0]:.1f}, {reached[1]:.1f}) mm")
    open_gently(robot, x_m, y_m, z_rel, yaw, GRIP_CLOSED, GRIP_RELEASE)
    time.sleep(0.5)
    _guard(abort)
    lift = lift_height(x_m, y_m)
    got = vertical(robot, lift, GRIP_RELEASE, vs)
    clear = got[2] - z_rel
    print(f"    들어올림 {got[2]*1000:.1f} mm (놓은 높이 위로 {clear*1000:.0f} mm)"
          + ("  ← 목표보다 낮다" if got[2] < lift - 0.003 else ""))
    grip = GRIP_RELEASE
    if clear < MIN_CLEAR:
        # 충분히 못 올라갔다. 그대로 옆으로 가면 집게가 말을 끌어 넘어뜨린다.
        print(f"    {MIN_CLEAR*1000:.0f} mm 도 못 올라갔다 — 집게를 마저 벌려 말 주위로 빠져나간다")
        open_gently(robot, got[0], got[1], got[2], yaw, GRIP_RELEASE, GRIP_OPEN,
                    step=0.003, dwell=0.1)
        grip = GRIP_OPEN
    sx, sy = stage_xy
    travel(robot, sx, sy, Z_PREGRASP, grip, speed)     # 지금 높이 그대로 수평으로
    return reached


# ── 경로 계획기 1단계 실행 (2026-10-22) ─────────────────────────────────
# 계획(tools/planner.py)의 접근 yaw·근접 경계 높이·관절 경로를 따른다.
#   free     — 계획한 관절 직선을 /joint_ctrl_single 로 촘촘히 스트리밍 (Robot.stream_joints).
#              /pos_cmd 한 번 보내기는 관절마다 진행이 달라 경로가 최대 41 mm 휜다 (2026-10-22 실측).
#   vertical — 수직 스트리밍 (/pos_cmd)
#   descend  — 접촉 감지 하강
# 말 높이가 모두 같다는 가정에서, 집는 높이보다 일찍 닿으면 정상이 아니다:
#   pick  — 빗나가 말 위에 올라탔다 → 닫지 않고 올라와 실패
#   place — 목적지에 무언가 있다    → 놓지 않고 들고 올라와 실패

EARLY_TOUCH_PICK = 0.003
EARLY_TOUCH_PLACE = 0.005


class HoldingFailure(RuntimeError):
    """실패했지만 말을 여전히 물고 있다 (상태 기계는 HOLDING 으로 돌아가야 한다)."""


def _transit(robot: Robot, waypoints, grip: float, speed: float,
             abort: threading.Event | None) -> None:
    vs = vertical_speed(speed)
    for wp in waypoints:
        _guard(abort)
        x, y, z = (v / 1000.0 for v in wp.xyz)
        if wp.kind == "free":
            robot.stream_joints(wp.q, grip)
            robot.move(x, y, z, wp.yaw, gripper=grip)      # 다음 /pos_cmd 구간의 기준을 맞춘다
        elif wp.kind == "vertical":
            vertical(robot, z, grip, vs, yaw=wp.yaw)
        else:
            raise ValueError(f"이동 구간에 올 수 없는 경로점: {wp.kind}")


def _descend_index(plan) -> int:
    return next(i for i, w in enumerate(plan.waypoints) if w.kind == "descend")


def _mark(marks: list | None, name: str) -> None:
    """단계 시각 기록 (평가용, 2026-11-10). marks 가 None 이면 아무것도 안 한다."""
    if marks is not None:
        marks.append((name, round(time.time(), 4)))


def pick_planned(robot: Robot, plan, speed: float = 0.0,
                 abort: threading.Event | None = None, marks: list | None = None) -> float:
    """계획대로 집고 근접 경계 높이에서 대기한다. 집은 높이(플랜지 m)를 돌려준다.
    marks 에 단계 끝 시각을 남긴다: approach, descend, grip, lift."""
    vs = vertical_speed(speed)
    i = _descend_index(plan)
    d, up = plan.waypoints[i], plan.waypoints[i + 1]
    x, y, floor = (v / 1000.0 for v in d.xyz)
    print(f"  [집기·계획] ({d.xyz[0]:.0f}, {d.xyz[1]:.0f}) mm  yaw {math.degrees(d.yaw):.0f}°  "
          f"경계 {plan.approach_z:.0f} → 집는 높이 {d.xyz[2]:.1f} → 대기 {up.xyz[2]:.0f} mm  ({plan.route})")
    _transit(robot, plan.waypoints[:i], GRIP_OPEN, speed, abort)
    _mark(marks, "approach")
    _guard(abort)
    here = robot.xyz()
    z_at, touched = lower_until_touch(robot, x, y, here[2] if here else plan.approach_z / 1000.0,
                                      GRIP_OPEN, floor, fast_speed=vs, yaw=d.yaw)
    _mark(marks, "descend")
    if touched and z_at > floor + EARLY_TOUCH_PICK:
        vertical(robot, plan.approach_z / 1000.0, GRIP_OPEN, vs, yaw=d.yaw)
        raise RuntimeError(f"집기 실패 — 집는 높이보다 {(z_at - floor)*1000:.0f} mm 위에서 닿았다 "
                           "(빗나가 말 위에 올라탔다)")
    robot._publish(x, y, z_at, d.yaw, GRIP_CLOSED)
    time.sleep(2.0)
    _guard(abort)
    if not check_holding(robot, GRIP_CLOSED):
        vertical(robot, up.xyz[2] / 1000.0, GRIP_CLOSED, vs, yaw=d.yaw)
        raise RuntimeError("집기 실패 — 그 자리에 말이 없거나 빗나갔다")
    _mark(marks, "grip")
    got = vertical(robot, up.xyz[2] / 1000.0, GRIP_CLOSED, vs, yaw=up.yaw)
    _mark(marks, "lift")
    print(f"    들어올림 {got[2]*1000:.1f} mm (말 바닥이 보드 위 {(got[2]-z_at)*1000:.0f} mm)")
    return float(z_at)


def place_planned(robot: Robot, plan, z_board: float, hold_offset: float, speed: float = 0.0,
                  abort: threading.Event | None = None, marks: list | None = None) -> tuple[float, float]:
    """계획대로 들고 가서 놓고 놓은 뒤 높이까지 올라온다 (영점 복귀는 부른 쪽이).
    marks 에 단계 끝 시각을 남긴다: transport, descend, release, retreat."""
    vs = vertical_speed(speed)
    if not check_holding(robot, GRIP_CLOSED):
        raise RuntimeError("물고 있는 말이 없다")
    i = _descend_index(plan)
    d, up = plan.waypoints[i], plan.waypoints[i + 1]
    x, y = d.xyz[0] / 1000.0, d.xyz[1] / 1000.0
    floor = z_board + hold_offset
    print(f"  [놓기·계획] ({d.xyz[0]:.0f}, {d.xyz[1]:.0f}) mm  yaw {math.degrees(d.yaw):.0f}°  "
          f"경계 {plan.approach_z:.0f} → 놓는 높이 {floor*1000:.1f} → {up.xyz[2]:.0f} mm  ({plan.route})")
    _transit(robot, plan.waypoints[:i], GRIP_CLOSED, speed, abort)
    _mark(marks, "transport")
    _guard(abort)
    here = robot.xyz()
    z_rel, touched = lower_until_touch(robot, x, y, here[2] if here else plan.approach_z / 1000.0,
                                       GRIP_CLOSED, floor, fast_speed=vs, yaw=d.yaw)
    _mark(marks, "descend")
    if touched and z_rel > floor + EARLY_TOUCH_PLACE:
        vertical(robot, plan.approach_z / 1000.0, GRIP_CLOSED, vs, yaw=d.yaw)
        raise HoldingFailure(f"놓기 실패 — 놓는 높이보다 {(z_rel - floor)*1000:.0f} mm 위에서 닿았다 "
                             "(목적지에 무언가 있다). 말은 들고 있다")
    at = robot.xyz()
    reached = (at[0] * 1000.0, at[1] * 1000.0) if at else (d.xyz[0], d.xyz[1])
    print(f"    놓는 높이 {z_rel*1000:.1f} mm, 실제 ({reached[0]:.1f}, {reached[1]:.1f}) mm")
    open_gently(robot, x, y, z_rel, d.yaw, GRIP_CLOSED, GRIP_RELEASE)
    time.sleep(0.5)
    _mark(marks, "release")
    _guard(abort)
    vertical(robot, up.xyz[2] / 1000.0, GRIP_RELEASE, vs, yaw=up.yaw)
    _mark(marks, "retreat")
    return reached


def run_command(robot: Robot, src_board, dst_board, tf: BoardToRobot,
                speed: float = 0.0, abort: threading.Event | None = None,
                raise_m: float = GRASP_RAISE) -> dict:
    """출발 물체를 집어 목적지에 놓는다. 보드 mm 로 받는다."""
    z_board = load_plane()
    print(f"보드면 z {z_board*1000:.1f} mm (grasp_tcp {(z_board-TCP_OFFSET)*1000:.1f} mm)")
    sx, sy = tf.check(src_board, "출발")
    dx, dy = tf.check(dst_board, "목적지")
    t0 = time.monotonic()
    z_grasp = pick_at(robot, sx / 1000.0, sy / 1000.0, z_board, speed, abort, raise_m=raise_m)
    placed = place_at(robot, dx / 1000.0, dy / 1000.0, z_board, speed=speed, abort=abort,
                      hold_offset=z_grasp - z_board)
    print("  화면 밖으로 물러난다.")
    go_zero(robot, GRIP_OPEN)
    dt = time.monotonic() - t0
    print(f"완료 — {dt:.0f}초")
    return {"src_board_mm": list(src_board), "dst_board_mm": list(dst_board),
            "src_robot_mm": [sx, sy], "dst_robot_mm": [dx, dy],
            "placed_robot_mm": list(placed), "seconds": round(dt, 1)}



# ── 뷰어에서 쓰는 백그라운드 실행기 ──────────────────────────────────────

class Executor:
    """pick / place / 복구를 하나씩 백그라운드에서 수행한다.

    제스처 시나리오(2026-09-29)에서는 pick 과 place 가 따로 온다:
        pick  — 물체를 집어 **그 물체의 xy 위에서 높이만 올린 채** 멈춘다. zero 로 가지 않는다.
        place — 든 채로 목적지로 가서 놓고, 화면 밖(zero)으로 물러난다.
    한 번에 하나만 받는다. 결과는 events 큐로 돌려주고, 상태 기계는 뷰어의 메인
    스레드가 그 큐를 읽어 바꾼다 (상태를 두 스레드가 동시에 건드리지 않게).

    정지는 PC 키보드 x → abort(). 이동·하강·개방 루프 안에서 즉시 멈춘다.
    """

    KIND = {"pick": "집기", "place": "놓기", "recover": "복구"}

    def __init__(self, tf: BoardToRobot, speed: float = 0.0,
                 grasp_raise: float = GRASP_RAISE, plan: bool = False) -> None:
        import queue
        self.tf = tf
        self.speed = speed
        self.grasp_raise = grasp_raise
        self.plan = plan                          # 경로 계획기 1단계 (작업환경 스냅샷 필요)
        self.workspace = None                     # workspace.Snapshot — pick 직전에 set_workspace
        self.last_plan = None
        self._hold_offset: float | None = None   # 지금 들고 있는 말: 집은 높이 - 보드면
        self._hold_yaw: float | None = None
        self.status = "대기"
        self.busy = False
        self.events: "queue.Queue[tuple[str, str, dict]]" = queue.Queue()
        self._abort = threading.Event()
        self._robot: Robot | None = None
        self._lock = threading.Lock()

    # -- 제출 -------------------------------------------------------------
    def submit_pick(self, src_board, tag: str = "") -> bool:
        return self._start("pick", lambda r: self._do_pick(r, src_board), tag)

    def submit_place(self, dst_board, tag: str = "") -> bool:
        return self._start("place", lambda r: self._do_place(r, dst_board), tag)

    def submit_recover(self, tag: str = "") -> bool:
        return self._start("recover", self._do_recover, tag)

    def arm_at_zero(self) -> bool | None:
        """팔이 영점 자세인가 (작업환경 스냅샷 조건). 아직 팔에 붙지 않았으면 None.
        쉬는 동안에는 /end_pose 를 돌리지 않으므로 마지막으로 본 위치다 — 동작은 늘 zero 로 끝난다."""
        if self.busy:
            return False
        cur = self._robot.xyz() if self._robot is not None else None
        if cur is None:
            return None
        return math.dist(cur, ZERO_XYZ) < 0.005

    def set_workspace(self, snapshot) -> None:
        self.workspace = snapshot

    def abort(self) -> None:
        if self.busy:
            self._abort.set()
            self.status = "정지 요청"

    # -- 내부 -------------------------------------------------------------
    def _start(self, kind: str, fn, tag: str) -> bool:
        with self._lock:
            if self.busy:
                return False
            self.busy = True
        self._abort.clear()
        threading.Thread(target=self._run, args=(kind, fn, tag), daemon=True).start()
        return True

    def _robot_ready(self) -> Robot:
        if self._robot is None:
            self._robot = Robot()
            if wait_pose(self._robot) is None:
                self._robot = None
                raise RuntimeError("/end_pose 없음 — 드라이버·enable 확인")
        self._robot.stop_event = self._abort
        return self._robot

    def _run(self, kind: str, fn, tag: str) -> None:
        name = self.KIND[kind]
        try:
            robot = self._robot_ready()
            self.status = f"{name} 중 {tag}".strip()
            t0 = time.monotonic()
            info = fn(robot) or {}
            info["seconds"] = round(time.monotonic() - t0, 1)
            self.status = f"{name} 완료 {tag} ({info['seconds']:.0f}초)".replace("  ", " ")
            self.events.put((kind, "ok", info))
        except StopRequested:
            self.status = "정지됨 — PC 에서 h 로 복구"
            print(f"  ★ {name} 정지됨 (키보드 x)", file=sys.stderr, flush=True)
            self.events.put((kind, "stopped", {}))
        except Exception as e:                       # noqa: BLE001
            self.status = f"{name} 실패: {e}"
            print(f"  ★ {name} 실패: {e}", file=sys.stderr, flush=True)
            # 집기에 실패하면 빈손으로 보드 위에 떠 있다. 화면을 가리지 않게 물러난다.
            if kind == "pick" and self._robot is not None:
                try:
                    self._robot.stop_event = None
                    go_zero(self._robot, GRIP_OPEN)
                except Exception:                    # noqa: BLE001
                    pass
            self.events.put((kind, "fail", {"error": str(e),
                                            "holding": isinstance(e, HoldingFailure)}))
        finally:
            self.busy = False

    def _do_pick(self, robot: Robot, src_board) -> dict:
        if self.plan:
            return self._do_pick_planned(robot, src_board)
        z_board = load_plane()
        sx, sy = self.tf.check(src_board, "출발")
        z_grasp = pick_at(robot, sx / 1000.0, sy / 1000.0, z_board, self.speed, self._abort,
                          raise_m=self.grasp_raise)
        self._hold_offset = z_grasp - z_board
        at = robot.xyz()
        return {"src_robot_mm": [round(sx, 1), round(sy, 1)],
                "grasp_z_mm": round(z_grasp * 1000.0, 1),
                "hold_z_mm": round(at[2] * 1000.0, 1) if at else None}

    def _do_place(self, robot: Robot, dst_board) -> dict:
        if self.plan:
            return self._do_place_planned(robot, dst_board)
        z_board = load_plane()
        dx, dy = self.tf.check(dst_board, "목적지")
        # 집은 높이를 모르면(복구 뒤 등) 설정값으로 본다. 그보다 일찍 닿으면 접촉 감지가 멈춘다.
        offset = self._hold_offset if self._hold_offset is not None else self.grasp_raise
        placed = place_at(robot, dx / 1000.0, dy / 1000.0, z_board,
                          speed=self.speed, abort=self._abort, hold_offset=offset)
        self._hold_offset = None
        robot.stop_event = None          # 물러나는 동작은 끊지 않는다
        go_zero(robot, GRIP_OPEN)
        return {"dst_robot_mm": [round(dx, 1), round(dy, 1)],
                "placed_robot_mm": [round(v, 1) for v in placed]}

    # -- 경로 계획기 ----------------------------------------------------------
    def _start_state(self, robot: Robot):
        """계획 출발점: (관절 rad, 플랜지 mm, yaw 또는 None). 아래를 향하지 않으면 yaw 는 None."""
        import kinematics as K
        from planner import tilt_deg
        robot.spin(0.3)
        q = robot.joint_q()
        if q is None:
            raise RuntimeError("관절 상태(/joint_states_single)를 못 받았다")
        T = K.fk(q)
        yaw = math.atan2(T[1, 0], T[0, 0]) if tilt_deg(T) < 5.0 else None
        return np.asarray(q, float), tuple(T[:3, 3]), yaw

    def _obstacles(self, exclude_board=None) -> list:
        from workspace import MATCH_MM
        snap = self.workspace
        out = []
        for p in snap.pieces:
            if exclude_board is not None and math.dist(p.board_mm, exclude_board) <= 2 * MATCH_MM:
                continue
            out.append(self.tf.robot_mm(p.board_mm))
        return out

    def _planner(self, obstacles, z_board: float, offset: float):
        from planner import BOARD_Z, FINGERTIP, PIECE_H, Planner
        grasp_z = (z_board + offset) * 1000.0
        g = PIECE_H - (grasp_z - FINGERTIP - BOARD_Z)     # 말 꼭대기 → 손가락 끝
        return Planner(obstacles, grasp_z, g)

    def _do_pick_planned(self, robot: Robot, src_board) -> dict:
        if self.workspace is None:
            raise RuntimeError("작업환경 스냅샷이 없다 — 계획 모드에서는 집지 않는다")
        z_board = load_plane()
        sx, sy = self.tf.check(src_board, "출발")
        marks: list = [("start", round(time.time(), 4))]
        q0, xyz0, yaw0 = self._start_state(robot)
        pl = self._planner(self._obstacles(exclude_board=src_board), z_board, self.grasp_raise)
        plan = pl.plan_pick((sx, sy), q0, xyz0 if yaw0 is not None else None, yaw0)
        _mark(marks, "plan")
        self.last_plan = plan
        if not plan.ok:
            raise RuntimeError(f"계획 실패: {plan.reason}")
        z_grasp = pick_planned(robot, plan, self.speed, self._abort, marks)
        self._hold_offset = z_grasp - z_board
        self._hold_yaw = plan.yaw
        self.workspace.mark_picked(src_board)
        at = robot.xyz()
        return {"src_robot_mm": [round(sx, 1), round(sy, 1)],
                "grasp_z_mm": round(z_grasp * 1000.0, 1),
                "hold_z_mm": round(at[2] * 1000.0, 1) if at else None,
                "plan": plan.to_dict(), "marks": marks}

    def _do_place_planned(self, robot: Robot, dst_board) -> dict:
        if self.workspace is None:
            raise HoldingFailure("작업환경 스냅샷이 없다 — 계획 모드에서는 놓지 않는다")
        z_board = load_plane()
        dx, dy = self.tf.check(dst_board, "목적지")
        offset = self._hold_offset if self._hold_offset is not None else self.grasp_raise
        marks: list = [("start", round(time.time(), 4))]
        q0, xyz0, yaw0 = self._start_state(robot)
        pl = self._planner(self._obstacles(), z_board, offset)
        plan = pl.plan_place((dx, dy), q0, xyz0, yaw0 if yaw0 is not None else self._hold_yaw)
        _mark(marks, "plan")
        self.last_plan = plan
        if not plan.ok:
            raise HoldingFailure(f"계획 실패: {plan.reason}")
        placed = place_planned(robot, plan, z_board, offset, self.speed, self._abort, marks)
        self._hold_offset = self._hold_yaw = None
        self.workspace = None
        robot.stop_event = None          # 물러나는 동작은 끊지 않는다
        robot.stream_joints(np.zeros(6), GRIP_RELEASE)   # 계획기가 검사한 관절 직선으로 영점까지
        go_zero(robot, GRIP_OPEN)
        _mark(marks, "zero")
        return {"dst_robot_mm": [round(dx, 1), round(dy, 1)],
                "placed_robot_mm": [round(v, 1) for v in placed],
                "plan": plan.to_dict(), "marks": marks}

    def _do_recover(self, robot: Robot) -> dict:
        """정지된 자리에서 수직으로 들어올린 뒤, 물고 있으면 그대로 대기, 아니면 zero.

        정지 직후의 그리퍼 명령을 그대로 유지해야 한다 — 물고 있던 말을 공중에서
        떨어뜨리지 않으려면 여기서 그리퍼를 열면 안 된다.
        """
        cur = robot.xyz()
        if cur is None:
            raise RuntimeError("/end_pose 없음")
        last = robot._last_cmd
        grip = last[4] if last else GRIP_OPEN
        yaw = last[3] if last else TOP_DOWN_RPY[2]
        vertical(robot, max(cur[2], lift_height(cur[0], cur[1])), grip, vertical_speed(self.speed))
        w = gripper_width(robot)
        holding = (grip <= GRIP_CLOSED + 0.001 and w is not None
                   and w > GRIP_CLOSED + 0.002)
        if not holding:
            robot.stop_event = None
            go_zero(robot, GRIP_OPEN)
        return {"holding": holding,
                "gripper_mm": round(w * 1000.0, 1) if w is not None else None}

    def close(self) -> None:
        if self._robot is not None:
            try:
                self._robot.close()
            except Exception:                        # noqa: BLE001
                pass
            self._robot = None


# ── CLI ─────────────────────────────────────────────────────────────────

def last_from_log() -> tuple[tuple, tuple]:
    rows = [json.loads(l) for l in LOG_PATH.read_text().splitlines() if l.strip()]
    if not rows:
        raise RuntimeError(f"{LOG_PATH} 가 비어 있다")
    r = rows[-1]
    print(f"기록된 마지막 명령 #{r['command_id']}: "
          f"{r['source']['square']} → {r['destination']['square']}")
    return tuple(r["source"]["board_mm"]), tuple(r["destination"]["board_mm"])


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", type=float, nargs=2, metavar=("X", "Y"), help="출발 보드 mm")
    ap.add_argument("--dst", type=float, nargs=2, metavar=("X", "Y"), help="목적지 보드 mm")
    ap.add_argument("--from-log", action="store_true", help="selections.jsonl 의 마지막 명령")
    ap.add_argument("--dry", action="store_true", help="좌표 변환과 도달 확인만, 움직이지 않는다")
    ap.add_argument("--allow-stale", action="store_true", help="status 가 measured 가 아닌 교정도 허용")
    ap.add_argument("--speed", type=float, default=0.0,
                    help="mm/s. 0 = 드라이버 속도(50%%)로 그냥 간다 — 기본")
    ap.add_argument("--grasp-raise-mm", type=float, default=GRASP_RAISE * 1000.0,
                    help="보드면보다 이만큼 위에서 집는다 (가림막 실험). 0 = 예전 높이")
    args = ap.parse_args()

    if args.from_log:
        src, dst = last_from_log()
    elif args.src and args.dst:
        src, dst = tuple(args.src), tuple(args.dst)
    else:
        ap.error("--src/--dst 또는 --from-log 가 필요하다")

    try:
        tf = BoardToRobot.load(allow_stale=args.allow_stale)
    except (RuntimeError, FileNotFoundError) as e:
        print(f"\n{e}\n", file=sys.stderr)
        return 1
    res = tf.meta.get("residual_mm") or {}
    print(f"교정: status={tf.meta.get('status')} date={tf.meta.get('date')} "
          f"잔차 평균 {res.get('mean')} mm  배율 {tf.scale:.4f}")
    if tf.meta.get("status") != "measured":
        print("  ★ 이 교정은 신뢰할 수 없다. 배선 시험 용도로만 쓸 것.", file=sys.stderr)

    if args.dry:
        print("\n[dry] 움직이지 않는다.")
        z = load_plane()
        print(f"보드면 z {z*1000:.1f} mm")
        try:
            tf.check(src, "출발")
            tf.check(dst, "목적지")
        except ValueError as e:
            print(f"  ★ {e}", file=sys.stderr)
            return 1
        print("도달 확인 통과.")
        return 0

    robot = Robot()
    if wait_pose(robot) is None:
        print("/end_pose 를 못 받았다. 드라이버·enable 확인.", file=sys.stderr)
        return 1
    try:
        out = run_command(robot, src, dst, tf, speed=args.speed,
                          raise_m=args.grasp_raise_mm / 1000.0)
    except (ValueError, RuntimeError) as e:
        print(f"\n중단: {e}", file=sys.stderr)
        robot.close()
        return 1
    except Aborted:
        print("\n사용자 중단", file=sys.stderr)
        robot.close()
        return 1
    robot.close()
    print(json.dumps(out, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
