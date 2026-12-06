#!/usr/bin/env python3
"""
보드 좌표 ↔ Piper base 좌표 변환을 자동으로 구한다.

원리
  1. 팔이 보드 밖에 있을 때 기준 화면을 찍는다.
  2. 목표 (x, y, z) 로 보내고 화면을 찍어 기준과 비교 → 팔 영역만 남는다 (표식 불필요).
  3. 손목만 180° 돌려 한 번 더 찍는다. 그리퍼 비대칭으로 생기는 치우침이 반대로 뒤집히므로
     두 결과의 평균이 곧 회전축이다.
  4. 로봇이 보고한 /end_pose 와 카메라가 잰 보드 좌표를 한 쌍으로 모은다.
  5. 여러 쌍에서 회전·이동·배율을 최소자승으로 구한다. 팔이 보드에서 h 만큼 떠 있으면
     배율 s = H/(H-h) 로 나타나므로, 그 값으로 보드 면(z=0) 기준 변환으로 환산한다.

안전
  - MoveIt 을 거치지 않고 드라이버 내부 IK 로 간다. 충돌 검사가 없다.
  - 검증된 (295, 0, 140) 근처만 사용하고, 각 점마다 사람이 확인한 뒤 진행한다.
  - 언제든 Ctrl+C. 비상시 다른 터미널에서 enable_flag=false.

사용
  뷰어를 끄고 (카메라를 이 도구가 쓴다):
    source /opt/ros/humble/setup.bash && source ~/piper_moveit_ws/install/setup.bash
    export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1
    .venv/bin/python tools/board_robot_calib.py
"""
from __future__ import annotations

import argparse
import math
import pathlib
import sys
import time

import cv2
import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

import kinematics as K
import ocams
from board_refit import BoardTracker
from calib_core import load_yaml
from undistort import Undistorter

TOP_DOWN_RPY = (math.pi, 0.0, math.pi / 2)      # 실기 검증 자세 (공구가 정확히 아래)
ROT_TOL_DEG = 1.0           # 도착 판정: 목표 자세와 이만큼 이내
JOINT_STILL_DEG = 0.05      # 멈춤 판정: 0.05 초 사이 관절 변화가 이만큼 이하
GAMMA_LUT = np.array([((i / 255.0) ** 0.55) * 255 for i in range(256)]).astype(np.uint8)


class StopRequested(Exception):
    """정지 요청(PC 키보드 x). 팔은 그 자리에 고정된 뒤 이 예외가 올라간다."""


class Robot:
    """/pos_cmd 로 보내고 /end_pose 로 확인한다."""

    def __init__(self) -> None:
        import rclpy
        from rclpy.node import Node
        from geometry_msgs.msg import Pose
        from piper_msgs.msg import PosCmd
        from sensor_msgs.msg import JointState
        rclpy.init()
        self.rclpy = rclpy
        self.node = Node("board_robot_calib")
        self.pub = self.node.create_publisher(PosCmd, "/pos_cmd", 1)
        self.PosCmd = PosCmd
        self.pose: Pose | None = None
        self.joints: np.ndarray | None = None   # 실제 관절 6개 (rad)
        self.node.create_subscription(Pose, "/end_pose", self._on_pose, 5)
        self.node.create_subscription(JointState, "/joint_states_single", self._on_joints, 5)
        self.stop_event = None          # threading.Event. 설정되면 이동·하강 루프가 즉시 멈춘다
        self._last_cmd = None           # (x, y, z, yaw, gripper) 마지막으로 보낸 명령

    def _on_pose(self, msg) -> None:
        self.pose = msg

    def _on_joints(self, msg) -> None:
        if len(msg.position) >= 6:
            self.joints = np.array(msg.position[:6], float)

    def joint_q(self) -> np.ndarray | None:
        return getattr(self, "joints", None)

    def rot_err_deg(self, yaw: float) -> float | None:
        """/end_pose 자세와 (TOP_DOWN roll·pitch, yaw) 목표 자세의 차이 (deg). 자세를 모르면 None."""
        p = getattr(self, "pose", None)
        if p is None:
            return None
        o = p.orientation
        R_meas = K.quat_matrix(o.x, o.y, o.z, o.w)
        return K.rot_angle_deg(K.rpy_matrix(TOP_DOWN_RPY[0], TOP_DOWN_RPY[1], yaw), R_meas)

    def spin(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.rclpy.spin_once(self.node, timeout_sec=0.02)

    def xyz(self) -> tuple[float, float, float] | None:
        p = self.pose
        return None if p is None else (p.position.x, p.position.y, p.position.z)

    def _wait_subscriber(self, pub, timeout: float = 3.0) -> None:
        """발행자가 드라이버 구독자와 연결될 때까지 기다린다. 노드를 만들자마자 한 번만 보내면
        연결 전이라 그대로 버려진다 (2026-10-22: place_calib grip 의 닫기 명령이 드라이버에 안 감)."""
        end = time.monotonic() + timeout
        while pub.get_subscription_count() == 0 and time.monotonic() < end:
            self.rclpy.spin_once(self.node, timeout_sec=0.05)
        if pub.get_subscription_count() == 0:
            raise RuntimeError(f"{pub.topic_name} 구독자(드라이버)가 없다 — 드라이버 확인")

    def _publish(self, x: float, y: float, z: float, yaw: float, gripper: float) -> None:
        if not getattr(self, "_pub_ready", False):
            self._wait_subscriber(self.pub)
            self._pub_ready = True
        msg = self.PosCmd()
        msg.x, msg.y, msg.z = float(x), float(y), float(z)
        msg.roll, msg.pitch, msg.yaw = TOP_DOWN_RPY[0], TOP_DOWN_RPY[1], float(yaw)
        msg.gripper = float(gripper)
        self.pub.publish(msg)
        self._last_cmd = (float(x), float(y), float(z), float(yaw), float(gripper))

    def hold_here(self) -> None:
        """지금 위치를 목표로 다시 보내 그 자리에 세운다.
        한 번에 보내는 방식에서는 드라이버가 먼 목표를 향해 계속 가므로,
        멈추려면 현재 위치를 새 목표로 줘야 한다."""
        cur = self.xyz()
        if cur is None or self._last_cmd is None:
            return
        _, _, _, yaw, grip = self._last_cmd
        for _ in range(3):
            self._publish(cur[0], cur[1], cur[2], yaw, grip)
            self.spin(0.02)

    def stop_check(self) -> None:
        """정지 요청이 있으면 그 자리에 세우고 StopRequested 를 올린다."""
        if self.stop_event is not None and self.stop_event.is_set():
            self.hold_here()
            raise StopRequested()

    def move(self, x: float, y: float, z: float, yaw: float, gripper: float = 0.006,
             settle: float = 0.15, timeout: float = 60.0,
             speed_mm_s: float = 0.0,
             rate_hz: float = 30.0) -> tuple[float, float, float]:
        """목표로 이동한다.

        speed_mm_s = 0  (기본)
            목표를 /pos_cmd 로 한 번 보낸다. 드라이버가 속도를 50%로 고정해
            실어 보내므로(코드에 박혀 있음) 팔이 그 속도로 달린다. 원래 방식.

        speed_mm_s > 0
            목표점을 rate_hz 로 조금씩(속도×주기) 앞으로 밀어 준다. 팔은 항상
            코앞의 목표를 쫓게 되어 가속할 틈이 없고, 실제 속도가 speed_mm_s 가
            된다. 교정처럼 천천히·일정하게 움직여야 할 때 쓴다.
        """
        cur = self.xyz()
        goal = np.array([x, y, z], float)
        if cur is not None and speed_mm_s > 0:
            start_p = np.array(cur, float)
            dist_mm = float(np.linalg.norm(goal - start_p)) * 1000.0
            if dist_mm > 0.5:
                dt = 1.0 / max(rate_hz, 1.0)
                n = max(1, int(round(dist_mm / max(speed_mm_s * dt, 1e-6))))
                due = time.monotonic()
                for i in range(1, n + 1):
                    p = start_p + (goal - start_p) * (i / n)
                    self._publish(p[0], p[1], p[2], yaw, gripper)
                    due += dt
                    while time.monotonic() < due:
                        self.rclpy.spin_once(self.node, timeout_sec=0.002)
                    self.stop_check()
            else:
                self._publish(x, y, z, yaw, gripper)
        else:
            self._publish(x, y, z, yaw, gripper)
        # 도착 판정. "위치가 안 변한다"만으로 판정하면, 한 번에 보내는 방식(speed_mm_s=0)
        # 에서는 팔이 움직이기 시작하기도 전에(명령 지연) 도착했다고 보고 곧장 반환한다.
        # 그러면 "먼저 들어올린 뒤 수평 이동"이 무너져 낮은 높이로 옆으로 빠져나가며
        # 방금 놓은 말을 친다 (2026-09-29 실제로 발생: 들어올림 140.5 mm, 말 위로 0 mm).
        # 그래서 멈춤을 도착으로 인정하는 것은 다음 중 하나일 때뿐이다:
        #   목표 2 mm 이내 / 출발점에서 실제로 움직였다(도달 한계로 덜 간 경우) /
        #   1.5 초가 지나도록 전혀 안 움직였다(도달 불가 — 영영 기다리지 않는다)
        # 위치만 보면 같은 자리에서 yaw 만 바꿀 때 회전이 끝나기 전에 반환한다
        # (2026-10-20 실측: 관절 6 이 최대 10° 덜 돈 채 반환). 그래서 "멈춤"은 관절도 멈춘 것,
        # "목표 근처"는 자세도 목표 ROT_TOL_DEG 이내인 것으로 본다 (모르면 위치만 본다).
        start = time.monotonic()
        start_p = cur
        last, last_q, last_rot, still_since = None, None, None, None
        while time.monotonic() - start < timeout:
            self.spin(0.05)
            self.stop_check()
            now = self.xyz()
            if now is None:
                continue
            q = self.joint_q()
            rot = self.rot_err_deg(yaw)
            near = math.dist(now, (x, y, z)) < 0.002 and (rot is None or rot < ROT_TOL_DEG)
            moved = start_p is not None and math.dist(now, start_p) > 0.001
            waited = time.monotonic() - start > 1.5
            joints_still = (q is None or last_q is None
                            or float(np.max(np.abs(q - last_q))) < math.radians(JOINT_STILL_DEG))
            rot_still = rot is None or last_rot is None or abs(rot - last_rot) < JOINT_STILL_DEG
            if (last is not None and joints_still and rot_still
                    and max(abs(a - b) for a, b in zip(now, last)) < 0.0005):
                still_since = still_since or time.monotonic()
                if (near or moved or waited) and time.monotonic() - still_since > settle:
                    return now
            else:
                still_since = None
            last, last_q, last_rot = now, q, rot
        return self.xyz() or (x, y, z)

    # ── 관절 궤적 스트리밍 (경로 계획기 2단계, 2026-10-22) ─────────────────
    # /pos_cmd 한 번 보내기는 관절마다 진행이 달라 경로가 최대 41 mm 휜다 (tools/path_probe.py).
    # 계획한 관절 직선을 촘촘히 잘라 /joint_ctrl_single 로 연달아 보내면 팔이 그 길을 따라온다.
    # 드라이버는 rad → 0.001° 를 1000*180/3.14 로 바꾼다 (π 대신 3.14 → 0.05% 크게 간다). 되돌려 보낸다.
    DRIVER_RAD = 3.14 / math.pi

    def _publish_joints(self, q, gripper: float, speed: int) -> None:
        if getattr(self, "_jpub", None) is None:
            from sensor_msgs.msg import JointState
            self._JointState = JointState
            self._jpub = self.node.create_publisher(JointState, "joint_ctrl_single", 1)
            self._wait_subscriber(self._jpub)
        m = self._JointState()
        m.name = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "gripper"]
        m.position = [float(v) * self.DRIVER_RAD for v in q] + [float(gripper)]
        m.velocity = [0.0] * 6 + [float(speed)]
        self._jpub.publish(m)

    def stream_joints(self, q_goal, gripper: float, joint_speed_deg_s: float = 30.0,
                      rate_hz: float = 30.0, speed: int = 50, tol_deg: float = 0.3,
                      timeout: float = 10.0) -> np.ndarray | None:
        """지금 관절에서 q_goal 까지 관절 직선을 따라 간다 (가장 많이 도는 관절이
        joint_speed_deg_s, 처음·끝은 부드럽게). 도착한 관절을 돌려준다.
        speed: 펌웨어 MOVE J 속도(%) — 코앞 목표를 쫓을 만큼만 빠르면 된다."""
        self.spin(0.1)
        q0 = self.joint_q()
        if q0 is None:
            raise RuntimeError("관절 상태(/joint_states_single)를 못 받았다")
        q0, q_goal = np.asarray(q0, float), np.asarray(q_goal, float)
        span = float(np.max(np.abs(np.degrees(q_goal - q0))))
        duration = max(span / max(joint_speed_deg_s, 1e-6) * 1.5, 0.2)   # 부드러운 시작·끝 → 1.5배
        n = max(1, int(math.ceil(duration * rate_hz)))
        dt = 1.0 / rate_hz
        due = time.monotonic()
        for i in range(1, n + 1):
            s = i / n
            s = s * s * (3 - 2 * s)                    # smoothstep
            self._publish_joints(q0 + (q_goal - q0) * s, gripper, speed)
            due += dt
            while time.monotonic() < due:
                self.rclpy.spin_once(self.node, timeout_sec=0.002)
            self.stop_check()
        # 끝: 다 올 때까지 같은 목표를 계속 준다
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self._publish_joints(q_goal, gripper, speed)
            self.spin(0.05)
            self.stop_check()
            q = self.joint_q()
            if q is not None and float(np.max(np.abs(np.degrees(np.asarray(q) - q_goal)))) < tol_deg:
                return np.asarray(q, float)
        return self.joint_q()

    def close(self) -> None:
        self.node.destroy_node()
        self.rclpy.shutdown()


class Camera:
    def __init__(self, device: str = "/dev/video0") -> None:
        self.cap = ocams.open_camera(device)
        self.und = Undistorter.from_config()
        self.gains = None

    def grab(self, n: int = 6) -> np.ndarray:
        """여러 장 평균 — 노이즈를 줄여 차이 영상을 깨끗하게 만든다."""
        acc = None
        for _ in range(n):
            ok, frame = self.cap.read()
            if not ok or frame is None:
                continue
            left, _ = ocams.separate_stereo(frame)
            img = ocams.to_bgr(left)
            if self.gains is None:
                self.gains = ocams.gray_world_gains(img)
            img = cv2.LUT(ocams.apply_gains(img, self.gains), GAMMA_LUT).astype(np.float32)
            acc = img if acc is None else acc + img
        img = (acc / max(1, n)).astype(np.uint8)
        return self.und(img) if self.und is not None else img

    def close(self) -> None:
        self.cap.release()


def marker_centroid(reference: np.ndarray, current: np.ndarray, quad,
                    chroma_thr: float = 12.0,
                    min_area_px: int = 800, max_area_px: int = 30000):
    """기준 화면과의 **색차**로 그리퍼가 문 유채색 말을 찾는다.

    팔과 보드는 둘 다 무채색이라 밝기 차이로는 팔·그림자·보드가 구분되지 않는다.
    반면 갈색 말은 색차가 크게 나므로(측정값 ~28 대 그림자 ~2) 색차만 쓰면
    팔도 그림자도 통째로 사라지고 말만 남는다.
    """
    ref_lab = cv2.cvtColor(reference, cv2.COLOR_BGR2LAB).astype(np.float32)
    cur_lab = cv2.cvtColor(current, cv2.COLOR_BGR2LAB).astype(np.float32)
    chroma = np.linalg.norm(cur_lab[:, :, 1:] - ref_lab[:, :, 1:], axis=2)
    chroma = cv2.GaussianBlur(chroma, (5, 5), 0)
    mask = (chroma > chroma_thr).astype(np.uint8) * 255
    board = np.zeros(mask.shape, np.uint8)
    cv2.fillPoly(board, [np.int32(quad)], 255)
    mask = cv2.bitwise_and(mask, board)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    n, labels, stats, cent = cv2.connectedComponentsWithStats(mask, 8)
    best, best_area = None, 0
    for i in range(1, n):
        a = stats[i, cv2.CC_STAT_AREA]
        if a > best_area and min_area_px <= a <= max_area_px:
            best, best_area = i, a
    if best is None:
        biggest = max((stats[i, cv2.CC_STAT_AREA] for i in range(1, n)), default=0)
        return None, mask, int(biggest)
    return (float(cent[best][0]), float(cent[best][1])), mask, int(best_area)


def fit_similarity(board_pts: np.ndarray, robot_pts: np.ndarray,
                   allow_reflection: bool = True):
    """보드 mm → 로봇 mm. 회전(또는 반사) + 균일 배율 + 이동.

    표준 Umeyama 는 행렬식을 +1 로 강제해 순수 회전만 낸다. 그런데 보드 좌표는
    영상(y축이 아래로)에서 유도되므로 로봇 좌표계와 손대칭이 반대다. 실제로
    로봇 +x ↔ 보드 +y, 로봇 +y ↔ 보드 +x 로 두 축이 맞바뀌며 행렬식은 -1 이다.
    반사를 못 쓰게 막으면 배율이 0.19 까지 찌그러지고 잔차가 50 mm 를 넘는다.
    """
    b, r = np.asarray(board_pts, float), np.asarray(robot_pts, float)
    bc, rc = b.mean(0), r.mean(0)
    B, R = b - bc, r - rc
    H = B.T @ R / len(b)
    U, S, Vt = np.linalg.svd(H)
    signs = [1, -1] if allow_reflection else [np.sign(np.linalg.det(Vt.T @ U.T))]
    best = None
    for d in signs:
        Rot = Vt.T @ np.diag([1, d]) @ U.T
        scale = float((S * [1, d]).sum() / (B ** 2).sum() * len(b))
        t = rc - scale * Rot @ bc
        res = np.linalg.norm((scale * (Rot @ b.T)).T + t - r, axis=1)
        if best is None or res.mean() < best[3].mean():
            best = (Rot, scale, t, res)
    return best


def board_mm_of(point_px, quad, board_mm: float):
    from perception.pipeline.board_geometry import homographies
    i2b, _ = homographies(np.float32(quad))
    b = cv2.perspectiveTransform(np.float32([[point_px]]), i2b)[0][0]
    return float(b[0] * board_mm / 8), float(b[1] * board_mm / 8)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--center", type=float, nargs=2, default=(0.295, 0.0),
                    help="검증된 기준점 (m). 이 주변만 사용한다")
    ap.add_argument("--step", type=float, default=0.05, help="격자 간격 m")
    # 주의: /pos_cmd 는 플랜지(link6) 기준이고 pick_place C++ 코드는 grasp_tcp 기준이다.
    # 둘은 97.55 mm 차이난다. 여기 값은 플랜지 기준이다. (place_calib.py 참고)
    ap.add_argument("--z", type=float, default=0.23755,
                    help="이동 높이 m, 플랜지 기준 (= grasp_tcp 0.140)")
    ap.add_argument("--board-mm", type=float, default=280.0)
    ap.add_argument("--camera-height", type=float, default=521.0)
    ap.add_argument("--auto", action="store_true", help="점마다 확인하지 않고 진행")
    ap.add_argument("--check", action="store_true", help="로봇을 움직이지 않고 준비 상태만 확인")
    ap.add_argument("--loaded", action="store_true",
                    help="말이 이미 그리퍼에 들어 있다 (벌리기·대기 생략)")
    ap.add_argument("--chroma-thr", type=float, default=12.0, help="색차 임계값")
    ap.add_argument("--min-area", type=int, default=800)
    ap.add_argument("--max-area", type=int, default=30000)
    ap.add_argument("--grip", type=float, default=0.006, help="말을 물 때 그리퍼 폭 m")
    ap.add_argument("--open", type=float, default=0.045, help="말을 넣을 때 벌리는 폭 m")
    ap.add_argument("--park", type=float, nargs=2, default=(0.18, 0.0),
                    help="기준 화면 찍을 때 팔을 치워둘 위치 m")
    ap.add_argument("--speed", type=float, default=15.0, help="이동 속도 mm/s (기본 15 — 느리게)")
    ap.add_argument("--rate", type=float, default=30.0, help="목표점 갱신 주기 Hz")
    ap.add_argument("--out", default=str(ROOT / "config/board_to_robot.yaml"))
    args = ap.parse_args()

    cx, cy = args.center
    s = args.step
    targets = [(cx + dx, cy + dy) for dy in (-s, 0.0, s) for dx in (-s, 0.0, s)]

    cam = Camera()
    robot = Robot()
    robot.spin(1.0)
    if robot.xyz() is None:
        print("로봇에서 /end_pose 가 오지 않는다. 드라이버와 enable 상태를 확인할 것.", file=sys.stderr)
        return 1
    print(f"현재 TCP: {tuple(round(v*1000) for v in robot.xyz())} mm")

    ref = cam.grab()
    if not args.check:
        print("\n-- 말 물리기 --")
        here = robot.xyz()
        if here is None:
            print("  /end_pose 를 못 받았다. 드라이버 상태 확인.", file=sys.stderr)
            return 1
        if not args.loaded:
            print(f"  그리퍼를 {args.open*1000:.0f} mm 로 벌린다.")
            robot.move(here[0], here[1], here[2], TOP_DOWN_RPY[2], gripper=args.open,
                       )
            time.sleep(1.5)
            input("  그리퍼 사이에 갈색 말을 넣고 엔터 > ")
        print(f"  {args.grip*1000:.0f} mm 로 물린다.")
        robot.move(here[0], here[1], here[2], TOP_DOWN_RPY[2], gripper=args.grip,
                   )
        time.sleep(1.5)
        px, py = args.park
        print(f"  기준 화면을 찍기 위해 팔을 ({px*1000:.0f}, {py*1000:.0f}) 로 치운다.")
        robot.move(px, py, args.z, TOP_DOWN_RPY[2], gripper=args.grip,
                   speed_mm_s=args.speed, rate_hz=args.rate)
        time.sleep(1.0)
        ref = cam.grab()

    bd_model = None
    from ultralytics import YOLO
    bd_model = YOLO(str(ROOT / "runs/phase1/board_pilot/weights/best.pt"))
    tracker = BoardTracker()
    det = bd_model.predict(ref, imgsz=1280, conf=0.25, verbose=False)[0]
    k = np.float32(det.keypoints.xy.cpu().numpy()[int(np.argmax(det.boxes.conf.cpu().numpy()))][:4])
    quad, used, _ = tracker.update(ref, k)
    if quad is None:
        print("보드 격자를 잡지 못했다. 뷰어에서 먼저 확인할 것.", file=sys.stderr)
        return 1
    print(f"보드 격자 확보 ({used}/32칸). 기준 화면 저장.")
    cv2.imwrite(str(ROOT / "data/ocams/calib_reference.png"), ref)

    # 기준 화면에 유채색 물체가 이미 있으면 말과 구별되지 않는다.
    lab_ref = cv2.cvtColor(ref, cv2.COLOR_BGR2LAB).astype(np.float32)
    bmask = np.zeros(ref.shape[:2], np.uint8)
    cv2.fillPoly(bmask, [np.int32(quad)], 255)
    neutral = float(np.percentile(np.linalg.norm(lab_ref[:, :, 1:] - 128.0, axis=2)[bmask > 0], 99))
    print(f"  기준 화면 보드 안 색도 p99 = {neutral:.1f} (낮을수록 좋다)")

    if args.check:
        corners = " ".join(f"({x:.0f},{y:.0f})" for x, y in quad)
        print(f"  보드 코너(화면): {corners}")
        print(f"  목표점 {len(targets)}개: " +
              ", ".join(f"({x*1000:.0f},{y*1000:.0f})" for x, y in targets))
        print("\n준비 완료. 실제 진행은 --check 없이 실행할 것.")
        robot.close(); cam.close()
        return 0

    pairs = []
    for i, (tx, ty) in enumerate(targets, 1):
        print(f"\n[{i}/{len(targets)}] 목표 ({tx*1000:.0f}, {ty*1000:.0f}, {args.z*1000:.0f}) mm")
        if not args.auto:
            ans = input("  엔터=이동, s=건너뛰기, q=중단 > ").strip().lower()
            if ans == "q":
                break
            if ans == "s":
                continue
        seen = []
        for yaw_deg, yaw in (("0", TOP_DOWN_RPY[2]), ("180", TOP_DOWN_RPY[2] - math.pi)):
            reached = robot.move(tx, ty, args.z, yaw, gripper=args.grip,
                                 speed_mm_s=args.speed, rate_hz=args.rate)
            time.sleep(0.4)
            img = cam.grab()
            c, mask, area = marker_centroid(ref, img, quad, args.chroma_thr,
                                            args.min_area, args.max_area)
            if c is None:
                print(f"  손목 {yaw_deg}°: 말을 찾지 못함 (가장 큰 색차 덩어리 {area}px)")
                cv2.imwrite(str(ROOT / f"data/ocams/calib_{i:02d}_{yaw_deg}_FAIL.png"), img)
                continue
            bm = board_mm_of(c, quad, args.board_mm)
            print(f"  손목 {yaw_deg}°: 화면({c[0]:6.1f},{c[1]:6.1f}) → 보드({bm[0]:6.1f},{bm[1]:6.1f}) mm"
                  f"  실제 도달 ({reached[0]*1000:.1f},{reached[1]*1000:.1f}) mm  영역 {area}px")
            seen.append((bm, reached))
            cv2.imwrite(str(ROOT / f"data/ocams/calib_{i:02d}_{yaw_deg}.png"), img)
        if len(seen) == 2:
            bm = tuple(np.mean([s[0] for s in seen], axis=0))
            rc = tuple(np.mean([s[1] for s in seen], axis=0))
            pairs.append((bm, (rc[0], rc[1])))
            print(f"  → 평균 보드({bm[0]:.1f},{bm[1]:.1f}) mm  ↔  로봇({rc[0]*1000:.1f},{rc[1]*1000:.1f}) mm")
        elif seen:
            print("  한쪽 자세만 성공 — 이 점은 버린다 (비대칭 보정 불가)")

    robot.close()
    cam.close()

    if len(pairs) < 3:
        print(f"\n쌍이 {len(pairs)}개뿐이라 계산할 수 없다 (3개 이상 필요).", file=sys.stderr)
        return 1

    board = np.array([p[0] for p in pairs])
    rob = np.array([p[1] for p in pairs]) * 1000.0      # mm 로 통일
    Rot, scale, t, res = fit_similarity(board, rob)
    theta = math.degrees(math.atan2(Rot[1, 0], Rot[0, 0]))
    height = args.camera_height * (1 - 1 / scale) if scale > 0 else 0.0
    print(f"\n== 결과 ({len(pairs)}쌍) ==")
    print(f"  회전 {theta:+.2f}°   이동 ({t[0]:.1f}, {t[1]:.1f}) mm   배율 {scale:.4f}")
    print(f"  배율로 역산한 팔 높이 {height:.0f} mm (명령 높이 {args.z*1000:.0f} mm)")
    print(f"  잔차 평균 {res.mean():.2f} mm, 최대 {res.max():.2f} mm")

    # 보드 면(z=0) 기준으로 환산: 배율을 1 로 되돌린다
    plane_scale = 1.0
    Rp, sp, tp, resp = fit_similarity(board, rob)   # 기록용 (동일)
    import yaml
    out = {
        "status": "measured",
        "date": time.strftime("%Y-%m-%d %H:%M:%S"),
        "model": "similarity_2d",
        "board_mm": args.board_mm,
        "camera_height_mm": args.camera_height,
        "measured_at_z_m": args.z,
        "rotation_deg": round(theta, 3),
        "scale": round(float(scale), 5),
        "translation_mm": [round(float(t[0]), 2), round(float(t[1]), 2)],
        "arm_height_from_scale_mm": round(float(height), 1),
        "residual_mm": {"mean": round(float(res.mean()), 2), "max": round(float(res.max()), 2)},
        "pairs": [{"board_mm": [round(float(b[0]), 1), round(float(b[1]), 1)],
                   "robot_mm": [round(float(r[0]), 1), round(float(r[1]), 1)]} for b, r in zip(board, rob)],
        "note": "robot_xy_mm = scale * R(rotation) @ board_xy_mm + translation",
    }
    pathlib.Path(args.out).write_text(yaml.safe_dump(out, allow_unicode=True, sort_keys=False))
    print(f"  저장: {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
