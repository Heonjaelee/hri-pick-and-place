#!/usr/bin/env python3
"""놓고-물러나서-보는 방식의 보드↔로봇 캘리브레이션.

위에서 내려다보는 카메라로는 그리퍼에 물린 말이 그리퍼에 가려 보이지 않는다.
그래서 말을 든 채로 재지 않고, 지정한 좌표에 **놓고 팔을 화면 밖으로 뺀 뒤** 잰다.
측정 순간 화면에는 빈 보드와 말 하나뿐이라 가림도 그림자도 없고,
말이 보드면에 놓여 있으므로 검증된 색 검출기(center_px = 바닥 접지점)가 그대로 쓰인다.

    park          팔을 보드 밖으로 치우고 그리퍼를 연다
    grip          그리퍼를 닫아 말을 문다
    ready         그리퍼를 연 채 놓는 높이까지 내려가 말을 넣어 주길 기다린다
    pick X Y      (X,Y) mm 에 서 있는 말을 검증된 기하 그대로 집는다
    place X Y     물고 있는 말을 (X,Y) mm 에 놓고 물러나 측정·기록한다
    look X Y      팔을 치우고, 보드 위 말을 측정해 (X,Y) 와 짝지어 기록한다
    remeasure     저장된 사진으로 모든 대응점의 보드 좌표를 현재 설정으로 다시 계산한다
    status        모인 대응점을 보여준다
    fit           대응점으로 보드→로봇 변환을 계산해 저장한다
"""
from __future__ import annotations

import argparse
import json
import math
import pathlib
import sys
import time

import cv2
import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

import color_pieces
from board_refit import BoardTracker
from board_robot_calib import Camera, Robot, TOP_DOWN_RPY, board_mm_of, fit_similarity

# ── 좌표계 주의 ──────────────────────────────────────────────────────────
# real_pick_place_cycle_smooth.cpp 는 MoveIt 을 쓰고 엔드이펙터 링크가
# "grasp_tcp" 다 (setEndEffectorLink). URDF 에서 grasp_tcp 는
# gripper_base 에서 +0.09755 m 이고, gripper_base 는 link6 와 offset 0 이다.
# 반면 /pos_cmd 와 /end_pose 는 펌웨어의 GetArmEndPoseMsgs() 를 그대로 쓰므로
# 플랜지(link6) 기준이다. 두 값은 97.55 mm 차이나며 섞어 쓰면 보드를 뚫는다.
#
#     end_pose_z = grasp_tcp_z + TCP_OFFSET
TCP_OFFSET = 0.09755

# 손가락 끝은 플랜지에서 135.8 mm 아래다 (URDF joint7 원점 = 손가락 끝, 손가락 메시는
# 59.3~135.8 mm). grasp_tcp 보다 38 mm 더 아래. 보드면 높이(플랜지 140.1)에서 집으면
# 손가락 끝은 로봇 z 4.3 mm — 보드에 거의 닿아 있다.
FINGERTIP_FROM_FLANGE = 0.1358

TCP_PICK_PLACE = 0.050        # grasp_pose.position.z  (검증된 집고 놓는 높이)
TCP_PREGRASP = 0.140          # pregrasp_pose.position.z

Z_PICK_PLACE = TCP_PICK_PLACE + TCP_OFFSET    # 0.14755  (검증값, 참고용)
Z_PREGRASP = TCP_PREGRASP + TCP_OFFSET        # 0.23755  — 이동 높이

# 실제로 놓는 높이.
# TCP_PICK_PLACE(50 mm)는 로봇이 스스로 집은 말에 대한 값이다. 손으로 넣어 준
# 말은 집게에 7.5 mm 더 깊이 물려 있어서, 50 mm 에서 열면 7.5 mm 낙하한다.
# 이 grip 에서 말 바닥이 실제로 보드에 닿는 높이는 grasp_tcp 42.5 mm 로 측정됐다.
# (팔이 /end_pose 140 mm 에 있을 때 말이 바닥에 붙어 있었다.)
TCP_RELEASE = 0.0425
Z_RELEASE = TCP_RELEASE + TCP_OFFSET          # 0.14005 — 낙하 없음
GRIP_CLOSED = 0.017           # "validated grasp command"
ZERO_XYZ = (0.0561, 0.0, 0.2133)   # zero 자세의 /end_pose (m)
GRIP_OPEN = 0.055             # 집으러 접근할 때. 공중에서 미리 벌리므로 말을 치지 않는다.
                              # 말이 집게에 치우쳐 물리면 놓인 자리도 TCP 에서 6~7mm 벗어난다.
                              # 40mm 는 한쪽 여유가 7.1mm 뿐이라 그때 빗나간다 (실제로 실패했다).
GRIP_RELEASE = 0.032          # 놓을 때는 여기까지만, 그것도 조금씩 나눠 연다

# 팔의 최대 도달 거리 (실측). (420,90,181.7) 에서 466mm 에 막혔다.
# 이동 높이 238mm 를 확보하려면 xy 반경이 sqrt(466^2 - 238^2) = 401mm 이내여야 한다.
# 이보다 멀면 팔이 보드면에는 닿아도 말 위로 들어올릴 높이가 없어서,
# 빠져나가며 집게가 말을 끌어 넘어뜨린다. 여유를 두고 380mm 로 제한한다.
MAX_REACH = 466.0
SAFE_RADIUS = 380.0

# top-down 자세에서 xy 반경(mm)별로 플랜지가 올라갈 수 있는 최대 높이(mm). 실측 (2026-09-22).
# 반경 335mm 안쪽은 이동 높이 238mm 까지 닿는 것을 확인했다.
REACH_Z_MAX = ((335.0, 238.0), (355.0, 230.0), (410.0, 200.0), (445.0, 170.0), (460.0, 140.0))
LIFT_MARGIN = 0.005           # 한계 근처에서는 한계보다 이만큼 낮게 잡는다
VERTICAL_SPEED = 50.0         # mm/s — 수직 이동(들어올림·빠른 하강)을 조금씩 밀어 주는 속도
APPROACH_MARGIN = 0.015       # 빠른 하강은 보드면 15mm 위까지. 그 아래만 1mm 씩 접촉을 보며 내린다

PAIRS_PATH = ROOT / "results/place_calib.jsonl"
PLANE_PATH = ROOT / "config/board_plane.yaml"
OUT_PATH = ROOT / "config/board_to_robot.yaml"


def wait_pose(robot: Robot, timeout: float = 10.0):
    t0 = time.monotonic()
    while robot.xyz() is None and time.monotonic() - t0 < timeout:
        robot.rclpy.spin_once(robot.node, timeout_sec=0.1)
    return robot.xyz()


def find_board_in(img: np.ndarray):
    """이미 찍어 둔 사진에서 보드 격자를 잡는다 (카메라를 열지 않는다)."""
    from ultralytics import YOLO
    model = YOLO(str(ROOT / "runs/phase1/board_pilot/weights/best.pt"))
    det = model.predict(img, imgsz=1280, conf=0.25, verbose=False)[0]
    if det.keypoints is None or len(det.boxes) == 0:
        return None
    best = int(np.argmax(det.boxes.conf.cpu().numpy()))
    k = np.float32(det.keypoints.xy.cpu().numpy()[best][:4])
    return BoardTracker().update(img, k)[0]


def find_board(cam: Camera):
    """현재 화면에서 보드 격자를 잡는다. (quad, image) 또는 (None, image)."""
    from ultralytics import YOLO
    img = cam.grab()
    model = YOLO(str(ROOT / "runs/phase1/board_pilot/weights/best.pt"))
    det = model.predict(img, imgsz=1280, conf=0.25, verbose=False)[0]
    if det.keypoints is None or len(det.boxes) == 0:
        return None, img, 0
    best = int(np.argmax(det.boxes.conf.cpu().numpy()))
    k = np.float32(det.keypoints.xy.cpu().numpy()[best][:4])
    quad, used, _ = BoardTracker().update(img, k)
    return quad, img, used


def load_plane(release_tcp_mm: float | None = None) -> float:
    """놓는 높이(플랜지 기준). 여기가 하한이고, 닿으면 그 전에 멈춘다."""
    if release_tcp_mm is not None:
        return release_tcp_mm / 1000.0 + TCP_OFFSET
    if PLANE_PATH.exists():
        import yaml
        return float(yaml.safe_load(PLANE_PATH.read_text())["board_plane_z_m"])
    return Z_RELEASE


def lift_height(x: float, y: float) -> float:
    """그 xy 에서 올라갈 높이 (플랜지 m). 이동 높이 Z_PREGRASP 를 넘지 않고,
    도달 한계 근처에서는 한계보다 LIFT_MARGIN 낮게 잡는다.

    닿지 않는 높이를 한 번에 보내면 드라이버가 아예 움직이지 않는다.
    2026-09-29: 집은 뒤 260mm 로 들라고 했더니 반경 252mm 에서 한계 밖이라
    그대로 멈춰 있었다 (들어올림 140.4 mm, 말 위로 0 mm).
    """
    r = math.hypot(x, y) * 1000.0
    rs, zs = zip(*REACH_Z_MAX)
    if r <= rs[0]:
        return Z_PREGRASP
    return min(Z_PREGRASP, float(np.interp(r, rs, zs)) / 1000.0 - LIFT_MARGIN)


def vertical_speed(speed: float) -> float:
    """수직 이동 속도. 한 번에 보내기(speed 0)여도 수직 구간은 조금씩 밀어 준다."""
    return speed if speed > 0 else VERTICAL_SPEED


def vertical(robot: Robot, z: float, grip: float, speed: float = VERTICAL_SPEED,
             yaw: float = TOP_DOWN_RPY[2]) -> tuple:
    """지금 xy 에서 수직으로만 오르내린다.

    목표를 조금씩 밀어 주므로(스트리밍) 경로가 곧게 수직이고, 목표가 도달 한계
    밖이어도 닿는 데까지는 올라간다. 한 번에 보내면 드라이버의 관절 보간 경로라
    옆으로 휘고, 한계 밖이면 아예 움직이지 않는다.
    """
    cur = robot.xyz()
    return robot.move(cur[0], cur[1], z, yaw, gripper=grip,
                      speed_mm_s=vertical_speed(speed))


def travel(robot: Robot, x: float, y: float, z: float, grip: float,
           speed: float, travel_z: float = Z_PREGRASP) -> tuple:
    """수직으로 이동 높이까지 → 수평 이동 → 수직으로 z 까지.

    move() 는 현재 위치에서 목표까지 직선으로 간다. 낮은 곳에서 출발하면
    비스듬히 낮게 지나가며 물고 있는 말을 보드에 끌게 된다.
    이동 높이는 출발·도착 두 곳 모두에서 닿는 높이로 낮춘다. 한쪽이라도 한계
    밖이면 수평 이동 명령을 드라이버가 무시해 팔이 제자리에 남는다.
    """
    yaw = TOP_DOWN_RPY[2]
    cur = robot.xyz()
    up = min(max(z, travel_z), lift_height(cur[0], cur[1]), lift_height(x, y))
    if abs(cur[2] - up) > 0.001:
        vertical(robot, up, grip, speed)
    got = robot.move(x, y, up, yaw, gripper=grip, speed_mm_s=speed)
    if z < up - 0.001:
        return vertical(robot, z, grip, speed)
    return got


def _wait_still(robot: Robot, still_s: float = 0.2, timeout: float = 2.0) -> tuple | None:
    """팔이 still_s 동안 0.3mm 넘게 움직이지 않을 때까지 기다린다."""
    end = time.monotonic() + timeout
    last, since = robot.xyz(), time.monotonic()
    while time.monotonic() < end:
        robot.rclpy.spin_once(robot.node, timeout_sec=0.01)
        now = robot.xyz()
        if now is None or last is None or math.dist(now, last) > 0.0003:
            last, since = now, time.monotonic()
        elif time.monotonic() - since >= still_s:
            break
    return robot.xyz()


def fast_descend(robot: Robot, x: float, y: float, z_to: float, grip: float,
                 speed_mm_s: float = VERTICAL_SPEED, max_lag_mm: float = 6.0,
                 rate_hz: float = 30.0, yaw: float = TOP_DOWN_RPY[2]) -> tuple[float, float]:
    """지금 높이에서 z_to 까지 일정 속도로 조금씩 밀어 내린다 → (실제 z, 최대 지연 mm).

    무언가에 걸려 팔이 명령보다 max_lag_mm 넘게 뒤처지면 그 자리에 세운다.
    접촉으로 단정하지는 않는다 — 이어지는 1mm 하강이 다시 판정한다.
    """
    z0 = robot.xyz()[2]
    dt = 1.0 / rate_hz
    n = max(1, math.ceil((z0 - z_to) * 1000.0 / (speed_mm_s * dt)))
    due = time.monotonic()
    worst, over = 0.0, 0
    for i in range(1, n + 1):
        zc = z0 + (z_to - z0) * i / n
        robot._publish(x, y, zc, yaw, grip)
        due += dt
        while time.monotonic() < due:
            robot.rclpy.spin_once(robot.node, timeout_sec=0.002)
        robot.stop_check()
        cur = robot.xyz()
        if cur is None:
            continue
        lag = (cur[2] - zc) * 1000.0
        worst = max(worst, lag)
        over = over + 1 if lag > max_lag_mm else 0
        if over >= 2:
            robot.hold_here()
            print(f"    빠른 하강 중 팔이 {lag:.1f} mm 뒤처졌다 — 여기서부터 1mm 씩 내린다")
            break
    here = _wait_still(robot)
    return (float(here[2]) if here is not None else z_to), worst


def lower_until_touch(robot: Robot, x: float, y: float, z_from: float,
                      grip: float, z_floor: float = Z_PICK_PLACE,
                      step_mm: float = 1.0, tol_mm: float = 1.5,
                      settle: float = 0.4, fast_speed: float | None = None,
                      approach: float = APPROACH_MARGIN,
                      yaw: float = TOP_DOWN_RPY[2]) -> tuple[float, bool]:
    """z_floor 까지만 내려간다. 도중에 말이 닿으면 거기서 멈춘다.

    z_floor(=0.050)는 로봇이 스스로 집은 말에 대해 검증된 높이다. 손으로 넣어 준
    말은 집게에 물린 깊이가 매번 달라서 그 전에 바닥에 닿을 수 있고, 그때도
    계속 누르면 로봇 베이스가 들린다. 실제 z 가 명령 z 를 tol_mm 이상 못
    따라오면 닿은 것으로 보고 멈춘다.

    fast_speed 를 주면 z_floor + approach 까지는 그 속도로 한 번에 내려가고
    나머지만 1mm 씩 내린다. 1mm 씩만 내리면 이동 높이에서 보드까지 약 40초 걸렸다
    (2026-09-29: 집기 47초, 놓기 54초). 접촉은 보드면 근처에서만 생긴다 —
    로봇이 집은 말은 보드면에서, 손으로 넣어 준 말도 7.5mm 위에서 닿았다.
    """
    # 시작 높이는 명령값이 아니라 팔이 실제로 가 있는 높이여야 한다.
    # 먼 구석에서는 이동 높이 자체가 도달 한계를 넘어 팔이 못 올라가는데,
    # 그때 명령값에서 출발하면 첫 걸음부터 차이가 벌어져 접촉으로 오판한다.
    end = time.monotonic() + 0.6
    while time.monotonic() < end:
        robot.rclpy.spin_once(robot.node, timeout_sec=0.01)
    here = robot.xyz()
    z = here[2] if here is not None else z_from
    if abs(z - z_from) > 0.002:
        print(f"    시작 높이 {z*1000:.1f} mm (명령 {z_from*1000:.1f} mm) — 도달 한계로 보정")
    if fast_speed and z > z_floor + approach + 0.001:
        t0 = time.monotonic()
        z, lag = fast_descend(robot, x, y, z_floor + approach, grip, fast_speed, yaw=yaw)
        print(f"    빠른 하강 → {z*1000:.1f} mm ({time.monotonic()-t0:.1f}초, 최대 지연 {lag:.1f} mm)")
    misses = 0
    while z > z_floor + 1e-9:
        z = max(z - step_mm / 1000.0, z_floor)
        robot._publish(x, y, z, yaw, grip)
        end = time.monotonic() + settle
        while time.monotonic() < end:
            robot.rclpy.spin_once(robot.node, timeout_sec=0.005)
        robot.stop_check()
        cur = robot.xyz()
        if cur is None:
            continue
        # 무언가에 막히면 팔이 명령보다 **위에** 남는다 → (실제 - 명령) 이 양수.
        # 2026-10-01 까지는 부호가 거꾸로(명령 - 실제)여서 실제 접촉을 한 번도 잡지 못했다.
        # 기록에 남은 유일한 "접촉"은 도달 한계로 팔이 명령보다 아래 있던 오판이었다.
        err = (cur[2] - z) * 1000.0
        if err > tol_mm:
            misses += 1
            if misses >= 2:
                print(f"    z {z*1000:.1f} mm 에서 접촉 (오차 {err:.2f} mm). 더 내리지 않는다.")
                return float(cur[2]), True
        else:
            misses = 0
    return float(z), False


def measure_piece(cam: Camera, quad, board_mm: float, K,
                  camera_height: float = 636.0, piece_height: float | None = 48.0):
    """빈 보드 위 말 하나를 찾아 바닥 접지점을 보드 mm 로 돌려준다."""
    img = cam.grab()
    pieces, _, _ = color_pieces.detect(img, quad, K=K, board_mm=board_mm,
                                       camera_height_mm=camera_height,
                                       piece_height_mm=piece_height)
    if not pieces:
        return None, img, 0
    p = max(pieces, key=lambda q: q.area_cells)
    return board_mm_of(p.center_px, quad, board_mm), img, len(pieces)


def check_reach(x_mm: float, y_mm: float) -> bool:
    """작업 반경 안인지 본다. 밖이면 놓을 수는 있어도 빠져나올 수가 없다."""
    r = math.hypot(x_mm, y_mm)
    if r <= SAFE_RADIUS:
        return True
    z_max = math.sqrt(max(MAX_REACH ** 2 - r ** 2, 0.0))
    print(f"  ({x_mm:.0f}, {y_mm:.0f}) 은 xy 반경 {r:.0f}mm 로 한계 {SAFE_RADIUS:.0f}mm 를 넘는다.",
          file=sys.stderr)
    print(f"  그 거리에서는 최대 {z_max:.0f}mm 까지밖에 못 올라가 말을 넘어뜨린다.",
          file=sys.stderr)
    return False


def open_gently(robot: Robot, x: float, y: float, z: float, yaw: float,
                from_w: float, to_w: float, step: float = 0.001,
                dwell: float = 0.2) -> None:
    """그리퍼를 조금씩 나눠 연다.

    17mm 에서 80mm 로 한 번에 벌리면 손가락이 빠르게 휘둘리며 말을 쳐서 밀어낸다.
    실측: 같은 자리에 3번 놓았더니 말이 한 방향으로 4.7mm 씩, 누적 14.2mm 밀렸다.

    물체를 쥐고 있으면 명령은 17mm 여도 실제로는 물체 굵기(25~28mm)에 걸려
    최대 힘으로 조이고 있다. 그 상태로 명령 폭부터 열면 17→27 구간 내내 계속
    조이다가, 명령이 물체 굵기를 넘는 순간 조이던 힘이 한꺼번에 풀리며 물체가 튄다.
    그래서 먼저 **실제 폭으로 명령해 힘부터 빼고**, 거기서부터 조금씩 연다.
    """
    w = from_w
    w_now = gripper_width(robot)
    if w_now is not None and w_now > from_w + 0.001:
        w = w_now
        robot._publish(x, y, z, yaw, w)        # 같은 폭 → 벌어지지 않고 조이는 힘만 빠진다
        end = time.monotonic() + 0.4
        while time.monotonic() < end:
            robot.rclpy.spin_once(robot.node, timeout_sec=0.01)
    while w < to_w - 1e-9:
        w = min(w + step, to_w)
        robot._publish(x, y, z, yaw, w)
        end = time.monotonic() + dwell
        while time.monotonic() < end:
            robot.rclpy.spin_once(robot.node, timeout_sec=0.01)
        robot.stop_check()


def go_zero(robot: Robot, grip: float, speed: int = 10, seconds: float = 20.0) -> None:
    """SRDF 의 "zero" 자세(6축 전부 0)로 간다. 검증된 사이클이 마지막에 복귀하는 자세다.

    /pos_cmd 로 팔을 옆으로 치워 봐야 카메라에는 여전히 팔이 크게 잡힌다.
    zero 자세에서는 팔이 화면 밖으로 완전히 빠져 보드 32/32 칸이 다 보인다.
    속도는 joint_ctrl_single 의 velocity[6] 으로 준다 (1~100).
    """
    from sensor_msgs.msg import JointState
    pub = robot.node.create_publisher(JointState, "joint_ctrl_single", 1)
    m = JointState()
    m.name = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "gripper"]
    m.position = [0.0] * 6 + [float(grip)]
    m.velocity = [0.0] * 6 + [float(speed)]
    # zero 자세에서 /end_pose 는 (56.1, 0.0, 213.3) mm 로 반복 측정됐다.
    # 예전에는 도착 후에도 20초를 꽉 채워 발행해 한 과제에 20초씩 낭비했다.
    # 정지 요청은 보지 않는다 — 안전한 자세로 물러나는 동작이라 끊을 이유가 없다.
    end = time.monotonic() + seconds
    arrived_since = None
    while time.monotonic() < end:
        pub.publish(m)
        stop = time.monotonic() + 0.25
        while time.monotonic() < stop:
            robot.rclpy.spin_once(robot.node, timeout_sec=0.02)
        cur = robot.xyz()
        if cur is not None and math.dist(cur, ZERO_XYZ) < 0.003:
            arrived_since = arrived_since or time.monotonic()
            if time.monotonic() - arrived_since > 0.5:
                break
        else:
            arrived_since = None


def gripper_width(robot: Robot, timeout: float = 2.0) -> float | None:
    """/joint_states_feedback 의 7번째 값 = 실제 그리퍼 개폐 폭 (m)."""
    from sensor_msgs.msg import JointState
    got = {}

    def cb(m):
        if len(m.position) >= 7:
            got["w"] = float(m.position[6])

    sub = robot.node.create_subscription(JointState, "joint_states_feedback", cb, 5)
    end = time.monotonic() + timeout
    while "w" not in got and time.monotonic() < end:
        robot.rclpy.spin_once(robot.node, timeout_sec=0.05)
    robot.node.destroy_subscription(sub)
    return got.get("w")


def check_holding(robot: Robot, grip_cmd: float, margin: float = 0.001) -> bool:
    """말을 물고 있으면 실제 폭이 명령 폭보다 넓다 (말에 걸려 더 못 닫힌다).

    margin 2 → 1 mm (11-17): 48 mm 말을 물면 18.9 mm 라 명령 17 + 2 에 못 미쳐 "비었다" 로 나왔다.
    빈 그리퍼는 17.3 mm 로 닫혔다 — 기준 18 mm 는 그 사이.

    빈 채로 닫으면 명령한 폭까지 그대로 닫힌다. 이 차이로 집기 실패를 잡는다.
    실패를 모르고 지나가면 다음 점에서 엉뚱한 말을 찍어 거짓 대응점이 남는다.
    """
    w = gripper_width(robot)
    if w is None:
        print("    그리퍼 폭 피드백 없음 — 확인 생략", file=sys.stderr)
        return True
    held = w > grip_cmd + margin
    print(f"    그리퍼 실제 폭 {w*1000:.1f} mm (명령 {grip_cmd*1000:.0f} mm) → "
          + ("말을 물었다" if held else "비었다"))
    return held


def record_pair(rx_mm: float, ry_mm: float, board_mm: float, z_board: float,
                camera_height: float = 636.0, piece_height: float | None = 48.0) -> int:
    """지금 화면의 말을 재서 로봇 좌표와 짝지어 기록한다."""
    cam = Camera()
    quad, img, used = find_board(cam)
    if quad is None:
        print("보드 격자를 못 잡았다.", file=sys.stderr)
        cam.close()
        return 1
    print(f"  보드 격자 {used}/32칸")
    calib = ROOT / "config/camera_left.yaml"
    K = None
    if calib.exists():
        fs = cv2.FileStorage(str(calib), cv2.FILE_STORAGE_READ)
        K = fs.getNode("camera_matrix").mat()
        fs.release()
    bm, shot, n = measure_piece(cam, quad, board_mm, K, camera_height, piece_height)
    cv2.imwrite(str(ROOT / f"data/ocams/place_{rx_mm:.0f}_{ry_mm:.0f}.png"), shot)
    cam.close()
    if bm is None:
        print("  말을 찾지 못했다. 저장된 화면을 확인할 것.", file=sys.stderr)
        return 1
    if n > 1:
        print(f"  주의: 보드 위에 물체가 {n}개 보인다. 가장 큰 것을 썼다.")
    print(f"  말 위치 보드({bm[0]:.1f}, {bm[1]:.1f}) mm  ↔  로봇({rx_mm:.0f}, {ry_mm:.0f}) mm")
    PAIRS_PATH.parent.mkdir(parents=True, exist_ok=True)
    with open(PAIRS_PATH, "a") as f:
        f.write(json.dumps({"robot_mm": [rx_mm, ry_mm],
                            "board_mm": [round(float(bm[0]), 2), round(float(bm[1]), 2)],
                            "z_board_m": z_board,
                            "time": time.strftime("%Y-%m-%d %H:%M:%S")}) + "\n")
        f.flush()
        import os
        os.fsync(f.fileno())
    print(f"  기록: {PAIRS_PATH}")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["park", "ready", "grip", "pick", "place", "look", "remeasure", "status", "fit"])
    ap.add_argument("xy", type=float, nargs="*", help="place 에 쓸 X Y (mm)")
    ap.add_argument("--park-xy", type=float, nargs=2, default=(0.18, 0.0))
    ap.add_argument("--z", type=float, default=Z_PREGRASP, help="이동 높이 m")
    ap.add_argument("--grip-m", type=float, default=GRIP_CLOSED, help="무는 폭 m")
    ap.add_argument("--open-m", type=float, default=GRIP_OPEN, help="집으러 갈 때 벌리는 폭 m")
    ap.add_argument("--release-m", type=float, default=GRIP_RELEASE,
                    help="놓을 때 여는 폭 m (작을수록 말을 덜 친다)")
    ap.add_argument("--board-mm", type=float, default=269.0)
    ap.add_argument("--camera-height", type=float, default=636.0)
    ap.add_argument("--piece-height", type=float, default=48.0,
                    help="말 높이 mm. 사진 한 장에 말 하나뿐이라 자동 추정이 튄다")
    ap.add_argument("--speed", type=float, default=15.0, help="mm/s")
    ap.add_argument("--release-tcp", type=float, default=None,
                    help="놓는 높이 mm, grasp_tcp 기준. 생략하면 저장된 값(없으면 42.5)")
    ap.add_argument("--ready-xy", type=float, nargs=2, default=(0.295, 0.0),
                    help="말을 받을 위치 m")
    ap.add_argument("--stage-xy", type=float, nargs=2, default=(0.25, 0.0),
                    help="놓은 뒤 zero 로 가기 전에 거쳐가는 베이스 쪽 위치 m")
    ap.add_argument("--park-z", type=float, default=0.140,
                    help="파킹 높이 m. 높을수록 팔이 화면에서 커져 보드를 가린다")
    args = ap.parse_args()

    if args.cmd == "remeasure":
        rows = [json.loads(l) for l in PAIRS_PATH.read_text().splitlines() if l.strip()]
        fs = cv2.FileStorage(str(ROOT / "config/camera_left.yaml"), cv2.FILE_STORAGE_READ)
        K = fs.getNode("camera_matrix").mat(); fs.release()
        out = []
        for r in rows:
            f = ROOT / f"data/ocams/place_{r['robot_mm'][0]:.0f}_{r['robot_mm'][1]:.0f}.png"
            img = cv2.imread(str(f))
            if img is None:
                print(f"  사진 없음, 기존 값 유지: {f.name}", file=sys.stderr)
                out.append(r); continue
            quad = find_board_in(img)
            if quad is None:
                print(f"  격자 실패, 기존 값 유지: {f.name}", file=sys.stderr)
                out.append(r); continue
            ps = color_pieces.detect(img, quad, K=K, board_mm=args.board_mm,
                                     camera_height_mm=args.camera_height,
                                     piece_height_mm=args.piece_height)[0]
            if not ps:
                print(f"  말 없음, 기존 값 유지: {f.name}", file=sys.stderr)
                out.append(r); continue
            pc = max(ps, key=lambda z: z.area_cells)
            bm = board_mm_of(pc.center_px, quad, args.board_mm)
            old = r["board_mm"]
            print(f"  로봇({r['robot_mm'][0]:6.1f},{r['robot_mm'][1]:7.1f})  "
                  f"보드 ({old[0]:6.1f},{old[1]:6.1f}) → ({bm[0]:6.1f},{bm[1]:6.1f})")
            r = dict(r, board_mm=[round(float(bm[0]), 2), round(float(bm[1]), 2)],
                     board_mm_total=args.board_mm, piece_height_mm=args.piece_height)
            out.append(r)
        PAIRS_PATH.write_text("".join(json.dumps(r) + "\n" for r in out))
        print(f"\n{len(out)}개 갱신: {PAIRS_PATH}")
        return 0

    if args.cmd == "status" or args.cmd == "fit":
        rows = [json.loads(l) for l in PAIRS_PATH.read_text().splitlines() if l.strip()] \
            if PAIRS_PATH.exists() else []
        print(f"모인 대응점 {len(rows)}개")
        for r in rows:
            print(f"  로봇({r['robot_mm'][0]:7.1f},{r['robot_mm'][1]:7.1f})"
                  f"  ↔  보드({r['board_mm'][0]:7.1f},{r['board_mm'][1]:7.1f})")
        if args.cmd == "status":
            return 0
        if len(rows) < 3:
            print("3개 이상 필요하다.", file=sys.stderr)
            return 1
        board = np.array([r["board_mm"] for r in rows], float)
        rob = np.array([r["robot_mm"] for r in rows], float)
        Rot, scale, t, res = fit_similarity(board, rob)
        theta = math.degrees(math.atan2(Rot[1, 0], Rot[0, 0]))
        print(f"\n== 결과 ({len(rows)}쌍) ==")
        det = float(np.linalg.det(Rot))
        print(f"  회전 {theta:+.2f}°   이동 ({t[0]:.1f}, {t[1]:.1f}) mm   배율 {scale:.4f}")
        print(f"  행렬식 {det:+.0f}" + ("  [반사 — 영상 좌표계라 정상]" if det < 0 else "  [순수 회전]"))
        print(f"  잔차 평균 {res.mean():.2f} mm, 최대 {res.max():.2f} mm")
        for rr, e in zip(rows, res):
            flag = "   ← 이상치" if e > 3 * max(res.mean(), 0.2) and len(rows) > 3 else ""
            print(f"    로봇({rr['robot_mm'][0]:6.0f},{rr['robot_mm'][1]:6.0f})  잔차 {e:6.2f} mm{flag}")
        print("  배율은 1.000 에 가까워야 한다 (말이 보드면에 놓여 있으므로)")
        import yaml
        plane = load_plane()
        OUT_PATH.write_text(yaml.safe_dump({
            "status": "measured",
            "method": "place_and_retreat",
            "date": time.strftime("%Y-%m-%d %H:%M:%S"),
            "model": "similarity_2d",
            "board_mm": args.board_mm,
            "board_plane_z_m": plane,
            "rotation_deg": round(float(theta), 3),
            "scale": round(float(scale), 5),
            "reflection": bool(np.linalg.det(Rot) < 0),
            "translation_mm": [round(float(t[0]), 2), round(float(t[1]), 2)],
            "residual_mm": {"mean": round(float(res.mean()), 2),
                            "max": round(float(res.max()), 2)},
            "pairs": [{"board_mm": [round(float(b[0]), 1), round(float(b[1]), 1)],
                       "robot_mm": [round(float(r[0]), 1), round(float(r[1]), 1)]}
                      for b, r in zip(board, rob)],
            "note": "robot_xy_mm = scale * R(rotation) @ board_xy_mm + translation",
        }, allow_unicode=True, sort_keys=False))
        print(f"  저장: {OUT_PATH}")
        return 0

    robot = Robot()
    if wait_pose(robot) is None:
        print("/end_pose 를 못 받았다. 드라이버 확인.", file=sys.stderr)
        return 1
    px, py = args.park_xy
    yaw = TOP_DOWN_RPY[2]

    if args.cmd == "park":
        cur = robot.xyz()
        robot.move(cur[0], cur[1], max(cur[2], args.z), yaw, gripper=args.open_m,
                   speed_mm_s=args.speed)
        got = robot.move(px, py, args.z, yaw, gripper=args.open_m, speed_mm_s=args.speed)
        print(f"파킹 {tuple(round(v*1000) for v in got)}  그리퍼 {args.open_m*1000:.0f} mm 열림")
        robot.close()
        return 0

    if args.cmd == "ready":
        rx, ry = args.ready_xy
        z_floor = load_plane(args.release_tcp)
        print(f"({rx*1000:.0f}, {ry*1000:.0f}) 위로 이동해 그리퍼를 {args.open_m*1000:.0f} mm 로 연다.")
        travel(robot, rx, ry, args.z, args.open_m, args.speed)
        print(f"  {z_floor*1000:.1f} mm (grasp_tcp {(z_floor-TCP_OFFSET)*1000:.1f} mm) 까지 내린다.")
        z_stop, touched = lower_until_touch(robot, rx, ry, args.z, args.open_m, z_floor)
        print(f"\n  대기 높이 {z_stop*1000:.1f} mm = grasp_tcp {(z_stop-TCP_OFFSET)*1000:.1f} mm"
              + ("  [손가락이 닿아 멈춤]" if touched else ""))
        print("  말을 보드에 세운 채 집게 사이에 넣어 주십시오. 넣은 뒤 grip 을 실행합니다.")
        robot.close()
        return 0

    if args.cmd == "grip":
        cur = robot.xyz()
        robot.move(cur[0], cur[1], cur[2], yaw, gripper=args.grip_m)
        time.sleep(2.0)
        print(f"{args.grip_m*1000:.0f} mm 로 물었다.")
        # 말이 보드에 선 채로 물렸으므로, 이 높이가 곧 낙하 0 인 놓는 높이다.
        import yaml
        PLANE_PATH.write_text(yaml.safe_dump({
            "board_plane_z_m": round(float(cur[2]), 5),
            "grasp_tcp_z_mm": round(float(cur[2] - TCP_OFFSET) * 1000, 2),
            "date": time.strftime("%Y-%m-%d %H:%M:%S"),
            "note": "말이 보드에 선 채로 물린 높이. 같은 높이에서 열면 낙하 없이 놓인다.",
        }, allow_unicode=True, sort_keys=False))
        print(f"놓는 높이로 저장: {cur[2]*1000:.1f} mm (grasp_tcp {(cur[2]-TCP_OFFSET)*1000:.1f} mm)")
        robot.close()
        return 0

    if args.cmd == "pick":
        # 검증된 사이클과 같은 순서: 벌린 채 내려가 감싸고, 그 높이에서 닫는다.
        # 로봇이 스스로 집으면 물린 깊이가 검증된 기하와 일치하므로
        # 이후 놓을 때 낙하가 0 이 된다.
        if len(args.xy) != 2:
            print("pick 은 X Y (mm) 가 필요하다.", file=sys.stderr)
            robot.close()
            return 1
        z_board = load_plane(args.release_tcp)
        gx, gy = args.xy[0] / 1000.0, args.xy[1] / 1000.0
        print(f"[집기] ({args.xy[0]:.0f}, {args.xy[1]:.0f}) mm, 그리퍼 {args.open_m*1000:.0f} mm 로 벌린 채 접근")
        travel(robot, gx, gy, args.z, args.open_m, args.speed)
        z_at, touched = lower_until_touch(robot, gx, gy, args.z, args.open_m, z_board)
        if touched:
            print(f"  주의: {z_at*1000:.1f} mm 에서 무언가에 닿았다. 그 높이에서 집는다.")
        print(f"  {z_at*1000:.1f} mm 에서 {args.grip_m*1000:.0f} mm 로 닫는다.")
        robot._publish(gx, gy, z_at, yaw, args.grip_m)
        time.sleep(2.0)
        if not check_holding(robot, args.grip_m):
            print("  집기 실패. 여기서 멈춘다 (계속하면 거짓 대응점이 쌓인다).", file=sys.stderr)
            print("  팔만 안전 높이로 올린다.", file=sys.stderr)
            robot.move(gx, gy, args.z, yaw, gripper=args.grip_m, speed_mm_s=args.speed)
            robot.close()
            return 1
        lift = max(args.z, z_at + 0.12)
        print(f"  수직으로 {lift*1000:.0f} mm 까지 들어올린다.")
        got = robot.move(gx, gy, lift, yaw, gripper=args.grip_m, speed_mm_s=args.speed)
        print(f"    실제 {got[2]*1000:.1f} mm"
              + ("  (도달 한계)" if got[2] < lift - 0.003 else ""))
        travel(robot, px, py, args.park_z, args.grip_m, args.speed)
        print("  파킹 완료. 말을 물고 있다.")
        robot.close()
        return 0

    if args.cmd == "look":
        if len(args.xy) != 2:
            print("look 은 X Y (mm) 가 필요하다.", file=sys.stderr)
            robot.close()
            return 1
        go_zero(robot, args.open_m)
        robot.close()
        time.sleep(0.8)
        return record_pair(args.xy[0], args.xy[1], args.board_mm,
                           load_plane(args.release_tcp), args.camera_height, args.piece_height)

    # place X Y
    if len(args.xy) != 2:
        print("place 는 X Y (mm) 가 필요하다.", file=sys.stderr)
        robot.close()
        return 1
    z_board = load_plane(args.release_tcp)
    tx, ty = args.xy[0] / 1000.0, args.xy[1] / 1000.0

    print(f"[놓기] 목표 ({args.xy[0]:.0f}, {args.xy[1]:.0f}) mm, 보드면 z {z_board*1000:.1f} mm")
    if not check_reach(args.xy[0], args.xy[1]):
        robot.close()
        return 1
    if not check_holding(robot, args.grip_m):
        print("  물고 있는 말이 없다. 놓을 것이 없으므로 멈춘다.", file=sys.stderr)
        robot.close()
        return 1
    travel(robot, tx, ty, args.z, args.grip_m, args.speed)
    print(f"  {args.z*1000:.0f} mm 에서 {z_board*1000:.0f} mm 까지 1 mm 씩 내린다 (닿으면 멈춤).")
    z_release, touched = lower_until_touch(robot, tx, ty, args.z, args.grip_m, z_board)
    print(f"  놓는 높이 {z_release*1000:.1f} mm" + ("  [접촉 감지]" if touched else "  [검증 높이 도달]"))
    # 명령이 아니라 실제 도달 좌표를 기록한다. 가장자리에서는 팔이 끝까지
    # 못 가는 일이 있는데, 그때 명령값을 적으면 대응점이 통째로 거짓이 된다.
    at = robot.xyz()
    rx_mm, ry_mm = (at[0] * 1000.0, at[1] * 1000.0) if at else (args.xy[0], args.xy[1])
    err = math.hypot(rx_mm - args.xy[0], ry_mm - args.xy[1])
    print(f"  실제 도달 ({rx_mm:.1f}, {ry_mm:.1f}) mm  명령과 차이 {err:.2f} mm"
          + ("   ← 도달 실패, 이 점은 신뢰할 수 없다" if err > 5 else ""))
    print(f"  그리퍼를 {args.release_m*1000:.0f} mm 까지 천천히 연다.")
    open_gently(robot, tx, ty, z_release, yaw, args.grip_m, args.release_m)
    time.sleep(0.5)
    # 놓은 자리에서 바로 zero 로 가면 관절 공간 이동이라 그리퍼가 지나는 경로를
    # 통제할 수 없고, 먼 지점에서는 도달 한계로 충분히 올라가지도 못한 채 시작된다.
    # 그래서 (1) 최대한 수직으로 올리고 (2) 베이스 쪽으로 직교 후퇴한 뒤 (3) zero 로 간다.
    lift = max(args.z, z_release + 0.12)
    print(f"  수직으로 {lift*1000:.0f} mm 까지 들어올린다.")
    got = robot.move(tx, ty, lift, yaw, gripper=args.release_m, speed_mm_s=args.speed)
    clear = (got[2] - z_release) * 1000
    print(f"    실제 {got[2]*1000:.1f} mm  (말 위로 {clear:.0f} mm)"
          + ("  ← 도달 한계" if got[2] < lift - 0.003 else ""))
    # 보드 구석은 작업 범위 끝이라 40mm 정도밖에 못 올라간다. 그런데 말의 윗부분은
    # TCP 보다 30mm 넘게 솟아 있어서, 32mm 만 열린 집게 사이에 말이 그대로 남는다.
    # 그 상태로 수평 이동하면 집게가 말을 끌어 넘어뜨린다 (실제로 넘어뜨렸다).
    # 높이로는 풀 수 없으므로 — 구석에서는 올릴 높이가 없다 — 빠져나가기 전에
    # 집게를 더 벌려 말 주위로 통과시킨다. 이미 말에서 떨어진 상태에서 바깥으로
    # 벌리는 것이라 말을 치지 않는다.
    print(f"  빠져나가기 위해 집게를 {args.open_m*1000:.0f} mm 까지 마저 연다.")
    open_gently(robot, tx, ty, got[2], yaw, args.release_m, args.open_m,
                step=0.003, dwell=0.1)
    sx, sy = args.stage_xy
    print(f"  베이스 쪽 ({sx*1000:.0f}, {sy*1000:.0f}) 으로 물러난다.")
    robot.move(sx, sy, max(got[2], args.z), yaw, gripper=args.open_m, speed_mm_s=args.speed)
    print("  zero 자세로 완전히 물러난다.")
    go_zero(robot, args.open_m)
    robot.close()
    time.sleep(0.8)

    return record_pair(rx_mm, ry_mm, args.board_mm, z_board,
                       args.camera_height, args.piece_height)


if __name__ == "__main__":
    raise SystemExit(main())
