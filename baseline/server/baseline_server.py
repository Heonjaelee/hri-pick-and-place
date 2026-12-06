#!/usr/bin/env python3
"""
Quest Pro 'PiPER | MANUAL CONTROL' 앱(kr.ac.dgist.piper.manualbaseline) 용 PC 서버.

앱은 Hri_Quest 와 같은 경로로 붙는다 (adb reverse, USB):
    ws://127.0.0.1:8765  영상   — 바이너리 메시지 하나 = JPEG 한 장 (VideoReceiver 와 동일)
    ws://127.0.0.1:8766  명령   — 앱 → PC: 입력 JSON (24 Hz), PC → 앱: manual_status JSON (10 Hz)

앱 v0.4 (2026-10-28) 는 컨트롤러 **원시 신호**만 보낸다 (type "controller_input"):
    top:   app_focused, app_paused, headset_worn, video_fresh, status_fresh, challenge, sequence, timestamp_ms
    left / right: connected, position_tracked, orientation_tracked, stick_x, stick_y (-1..1),
                  trigger, grip (0..1), stick_pressed, trigger_pressed, grip_pressed,
                  button_a/b (right), button_x/y (left), *_press_count, *_release_count,
                  position_m, rotation_xyzw, ...
→ "어느 신호가 어떤 로봇 동작인가" 는 전부 이 파일의 map_controller_input() 이 정한다 (아래 표).
앱 v0.3 (type "manual_input": deadman/axis_x/axis_y/axis_z/gripper_open/... 로 이미 매핑된 패킷)
도 map_manual_input() 으로 받는다 (자동 감지; 부호는 10-27~28 에 검증된 그대로, --invert 만 적용).

┌ 컨트롤러 → 로봇 (v0.4, 2026-10-28) ─────────────────────────────────────────────────────┐
│ 오른쪽 그립 (grip > 0.5)                 데드맨: 쥐고 있는 동안만 움직인다                   │
│ 오른쪽 스틱 앞/뒤                        로봇 +x / -x (베이스 앞/뒤)                        │
│ 오른쪽 스틱 좌/우                        로봇 y (기본: 스틱 오른쪽 → -y = 로봇의 오른쪽)     │
│ 오른쪽 트리거 (> 0.5) + 스틱 앞/뒤       로봇 +z / -z  (이때 x, y 는 0)                     │
│ 오른쪽 A / B                             그리퍼 닫기 / 열기 (누르고 있는 동안 서서히)        │
│ 왼쪽 스틱 좌/우                          그리퍼 회전 (기본 90°, 30°~330°; 스틱 오른쪽 → 시계방향) │
│ 데드맨 + 왼쪽 X 두 번 (0.6 s 안)         영점 → HOME_MM 스위치 (작업 공간 밖일 때만)        │
│ 왼쪽 Y (누르고 있는 동안)                래치 정지 — 데드맨을 놓으면 풀린다. 홈 이동도 중단한다 │
│ 왼쪽 그립 / 왼쪽 트리거 / 스틱 클릭      (PC 에서는 쓰지 않음)                               │
└──────────────────────────────────────────────────────────────────────────────────────────┘
방향 부호는 --invert fwd,side,up,yaw,pitch 로 뒤집는다. 입력이 INPUT_TIMEOUT_S 동안 끊기면 데드맨을 놓은 것으로 본다
(정지 래치는 실제로 그립을 놓은 패킷이 와야 풀린다). 목표는 실제 자세보다 LEAD_MAX_M 이상 앞서지 못한다 (막히면 밀지 않는다).

사용:
    # 연결 검사만 (카메라 송신 + 패킷 수신/기록/매핑 표시, 로봇 없음)
    python -u baseline/server/baseline_server.py
    # 로봇 위치(/end_pose)를 Status 에 실어 보냄 (ROS 소스 필요, 팔은 안 움직임)
    python -u baseline/server/baseline_server.py --ros
    # 실제 조작 (★ 팔이 움직인다)
    python -u baseline/server/baseline_server.py --ros --execute --speed-mm-s 20

영점 → 조작 시작 자세 스위치:
    팔이 작업 공간 밖(영점 자세 등, 반경 < MIN_RADIUS_M)에 있을 때는 그립을 쥐어도 움직이지 않는다.
    그 상태에서 데드맨을 쥔 채 X 를 DOUBLE_TAP_S 안에 두 번 누르면 HOME_MM(250, 0, 205) 으로 이동한다
    (영점 자세 경유, probe_ik.py 와 같은 검증된 경로). 작업 공간 안에서는 X 두 번은 아무 일도 하지 않는다.

받은 패킷 원문은 baseline/logs/baseline_packets_<시각>.jsonl 에 전부 기록한다.
"""
from __future__ import annotations

import argparse
import asyncio
import dataclasses
import datetime as _dt
import json
import math
import pathlib
import sys
import threading
import time

ROOT = pathlib.Path(__file__).resolve().parents[2]        # ugrp_hri/  (이 파일: baseline/server/)
sys.path.insert(0, str(ROOT / "tools"))                     # 공용 라이브러리: kinematics, board_robot_calib, place_calib, video_stream
LOG_DIR = ROOT / "baseline" / "logs"

from video_stream import CameraSource   # noqa: E402  (oCamS 캡처 + JPEG)

PKG = "kr.ac.dgist.piper.manualbaseline"
FRESH_S = 1.0                # 이 시간 안에 프레임/패킷이 있으면 "fresh"
GRIP_OPEN, GRIP_CLOSED = 0.055, 0.017
GRIP_MIN, GRIP_MAX = 0.0, 0.070      # 그리퍼 폭 범위 (m)
GRIP_RATE = 0.020                    # 버튼을 누르고 있는 동안 벌리고 닫는 속도 (m/s)
Z_MIN, Z_MAX = 0.14011 + 0.020, 0.23755    # 보드면(플랜지) + 20 mm ~ 이동 높이
SAFE_RADIUS_M = 0.418                # 바깥 반경. 0.380 × 1.1 (2026-10-29 사용자 요청: 작업 영역 확대). 실제 한계는 IK 가 거른다:
                                     # top-down 자세는 z≈205 에서 r≈400, z≤180 에서 r≈418 까지 닿는다 (더 멀면 되돌림)
# 영점 자세(56, 0, 213 mm)처럼 베이스에 붙은 목표는 top-down 자세로 도달 불가 → 펌웨어가 무시한다
# (2026-10-27 실기: /pos_cmd 1555회 보냈는데 arm_status 4, 팔은 ±2 mm 만 떨림).
# 이 반경 안에서는 engage 하지 않는다 (투영하면 첫 틱에 15 cm 를 한 번에 가 버린다). 스위치로 HOME_MM 으로 올린다.
MIN_RADIUS_M = 0.182                 # 안쪽 반경. 0.200 / 1.1 (같은 요청). 더 안쪽은 top-down 으로 못 간다
TOP_DOWN_YAW = math.pi / 2
HOME_MM = (250.0, 0.0, 205.0)        # 조작 시작 자세 (플랜지, mm). probe_ik 높이 205 — 48 mm 말 위를 지난다
DOUBLE_TAP_S = 0.6                   # X 두 번 사이 최대 간격
# 그리퍼 회전(yaw) 허용 범위. 관절 6 ≈ 180° − yaw (+ 관절 1 만큼 이동) 이고 한계가 ±120° 라 HOME 에서 닿는 yaw 는
# 60°~300°, 작업 공간 전체로는 약 30°~330°. 그 밖은 IK 가 거른다 (회전만 되돌리고 이동은 유지). 기본 자세는 90°.
# 그리퍼가 대칭이라 90° ≡ 270° → 반시계로 돌리면 모든 손가락 방향을 만들 수 있다.
YAW_LO, YAW_HI = math.radians(30.0), math.radians(330.0)
YAW_CENTER = math.pi                 # 측정 yaw 를 되감는 중심 (범위의 가운데; 0°/360° 는 어차피 못 닿는다)
PITCH_LO, PITCH_HI = math.radians(-45.0), math.radians(45.0)   # 그리퍼 기울임(pitch) 허용 범위, 0 = 정확히 아래 (top-down)
AXIS_DEADZONE = 0.15                 # 스틱 중립 잡음
INPUT_TIMEOUT_S = 0.3                # 이보다 오래 패킷이 없으면 데드맨을 놓은 것으로 본다
GRIP_ON = 0.5                        # 오른쪽 그립 아날로그 값이 이 이상이면 "쥠"
TRIGGER_ON = 0.5                     # 오른쪽 트리거가 이 이상이면 스틱 앞/뒤 = z
LEAD_MAX_M = 0.015                   # 적분 목표가 측정 자세보다 이만큼 이상 앞서면 끌어당긴다 (막힌 팔을 계속 밀지 않게)
ZERO_LIFT_TIMEOUT_S = 6.0            # 홈 스위치: 낮은 자세면 먼저 Z_MAX 로 들어올리는 데 쓰는 최대 시간


# ─── 컨트롤러 → 로봇 매핑 (여기만 고치면 된다) ────────────────────────────────────────────
@dataclasses.dataclass
class Cmd:
    """패킷 하나를 로봇 관점의 명령으로 바꾼 것. 축은 -1..1, 방향은 로봇 베이스 좌표."""
    deadman: bool = False      # 쥐고 있는 동안만 움직인다
    stop: bool = False         # 누르고 있으면 래치 정지 (데드맨을 놓으면 풀린다)
    fwd: float = 0.0           # +x (베이스 앞)
    side: float = 0.0          # +y (베이스 왼쪽)
    up: float = 0.0            # +z
    yaw: float = 0.0           # 그리퍼 회전, + = 위에서 봤을 때 반시계
    pitch: float = 0.0         # 그리퍼 기울임 (왼쪽 스틱 앞/뒤), + = 스틱 앞
    open: bool = False         # 그리퍼 벌리기 (누르고 있는 동안)
    close: bool = False        # 그리퍼 닫기
    home_btn: bool = False     # 홈 스위치 버튼 (데드맨 + 두 번)
    home_taps: int | None = None   # 앱이 누적 누름 횟수를 주면 그것 (서버가 연결별 차분으로 바꾼다), 없으면 None
    valid: bool = False        # 컨트롤러 연결 + 앱 포커스 (false 면 데드맨도 false)
    zmode: bool = False        # 표시용: 트리거 z 모드
    worn: bool = True          # 표시용: 헤드셋 착용
    stale: bool = False        # 입력 끊김으로 만든 빈 명령 (정지 래치를 풀지 않는다)


def _dz(v: float) -> float:
    return 0.0 if abs(v) < AXIS_DEADZONE else v


def _f(d: dict, k: str) -> float:
    try:
        return float(d.get(k) or 0.0)
    except (TypeError, ValueError):
        return 0.0


def map_controller_input(pkt: dict, sign: dict, require_worn: bool) -> Cmd:
    """앱 v0.4 'controller_input' 원시 신호 → Cmd. 위 표가 곧 이 함수다."""
    L = pkt.get("left") or {}
    R = pkt.get("right") or {}
    worn = bool(pkt.get("headset_worn", True))
    valid = (bool(R.get("connected")) and bool(pkt.get("app_focused", True))
             and not bool(pkt.get("app_paused")) and (worn or not require_worn))
    deadman = valid and _f(R, "grip") > GRIP_ON
    zmode = _f(R, "trigger") > TRIGGER_ON
    sx, sy = _dz(_f(R, "stick_x")), _dz(_f(R, "stick_y"))
    return Cmd(
        deadman=deadman,
        stop=bool(L.get("button_y")),
        fwd=0.0 if zmode else sign["fwd"] * sy,
        side=0.0 if zmode else sign["side"] * sx,
        up=sign["up"] * sy if zmode else 0.0,
        yaw=sign["yaw"] * _dz(_f(L, "stick_x")),
        pitch=sign["pitch"] * _dz(_f(L, "stick_y")),
        open=bool(R.get("button_b")),
        close=bool(R.get("button_a")),
        home_btn=bool(L.get("button_x")),
        home_taps=int(L["button_x_press_count"]) if "button_x_press_count" in L else None,
        valid=valid, zmode=zmode, worn=worn,
    )


def map_manual_input(pkt: dict, sign: dict, yaw_axis: str) -> Cmd:
    """앱 v0.3 'manual_input' (앱이 이미 매핑한 패킷) → Cmd.
    sign 은 v0.3 전용(기본 전부 +1 = 2026-10-27~28 에 로봇으로 검증된 그대로, --invert 만 반영)."""
    axis = [_dz(_f(pkt, k)) for k in ("axis_x", "axis_y", "axis_z")]
    yaw_in = _dz(_f(pkt, yaw_axis)) if yaw_axis != "none" else 0.0
    if yaw_axis in ("axis_x", "axis_y", "axis_z"):
        axis[("axis_x", "axis_y", "axis_z").index(yaw_axis)] = 0.0
    return Cmd(
        deadman=bool(pkt.get("deadman")), stop=bool(pkt.get("stop")),
        fwd=sign["fwd"] * axis[0], side=sign["side"] * axis[1], up=sign["up"] * axis[2],
        yaw=sign["yaw"] * yaw_in,
        open=bool(pkt.get("gripper_open")), close=bool(pkt.get("gripper_close")),
        home_btn=bool(pkt.get("gripper_open")),       # v0.3: 그립 + X(gripper_open) 두 번
        valid=bool(pkt.get("tracking_valid", True)),
        zmode=abs(axis[2]) > 0.0,
    )


def map_packet(pkt: dict, sign: dict, require_worn: bool, yaw_axis: str, sign_v03: dict | None = None) -> Cmd | None:
    t = pkt.get("type")
    if t == "controller_input" or "left" in pkt or "right" in pkt:
        return map_controller_input(pkt, sign, require_worn)
    if t == "manual_input" or "deadman" in pkt or "axis_x" in pkt:
        return map_manual_input(pkt, sign_v03 or {k: 1.0 for k in ("fwd", "side", "up", "yaw", "pitch")}, yaw_axis)
    return None
# ──────────────────────────────────────────────────────────────────────────────────────────


class RobotBridge:
    """/end_pose·/joint_states_single 을 읽고(항상), --execute 일 때만 팔에 명령을 보낸다.

    ctrl="joint" (기본): 목표 자세를 적분 → 자체 IK(tools/kinematics.py) → /joint_ctrl_single 로
        관절 목표를 30 Hz 스트리밍 (MOVE J, 속도 %). /pos_cmd 스트리밍(MOVE P 50 % 고정)은
        목표가 바뀔 때마다 재계획해 팔이 떨렸다 (2026-10-27 실기).
    ctrl="pos": 예전 방식(/pos_cmd 스트리밍). 비교용.
    그리퍼: gripper_open/close 를 누르고 있는 동안 GRIP_RATE 로 서서히 벌리고 닫는다 → 누른 시간으로 폭을 정한다.
    state: "no_pose" / "outside" (작업 공간 밖, 스위치 대기) / "homing" / "idle" / "engaged" / "stopped"
    """

    def __init__(self, execute: bool, speed_mm_s: float, rate_hz: float,
                 ctrl: str = "joint", joint_speed: int = 20,
                 home_mm: tuple[float, float, float] = HOME_MM,
                 yaw_deg_s: float = 30.0, yaw_button: bool = False, pitch_deg_s: float = 30.0) -> None:
        import numpy as np
        from sensor_msgs.msg import JointState
        from board_robot_calib import Robot
        import kinematics as K
        self.np, self.K = np, K
        self.robot = Robot()
        self.joint_pub = self.robot.node.create_publisher(JointState, "/joint_ctrl_single", 1)
        self.JointState = JointState
        self.q_meas = None            # /joint_states_single 관절 6개 (rad)
        self.grip_meas = None
        self.robot.node.create_subscription(JointState, "/joint_states_single", self._on_joints, 5)
        self.execute = execute
        self.ctrl = ctrl
        self.joint_speed = int(joint_speed)
        self.speed = speed_mm_s / 1000.0
        self.dt = 1.0 / rate_hz
        self.home_mm = tuple(float(v) for v in home_mm)
        self.yaw_rate = math.radians(yaw_deg_s)
        self.yaw = TOP_DOWN_YAW
        self.pitch_rate = math.radians(pitch_deg_s)
        self.pitch = 0.0               # 그리퍼 기울임 (rad), 0 = top-down. 관절 제어(joint)에서만 쓴다
        # 왕복 회전 버튼(옵션, 기본 끔): 누르고 있는 동안 한 방향으로 돌고 범위 끝에서 방향이 바뀐다.
        self.yaw_button = yaw_button
        self.yaw_dir = 1.0
        self.target: list[float] | None = None     # m
        self.q_cmd = None
        self.grip: float | None = None   # 그리퍼 명령 폭. 첫 피드백으로 초기화하고, 그 뒤로는 버튼으로만 바뀐다
        self.stop_latched = False
        # Y(정지)는 홈 이동(go_home)도 중단시킨다: Robot.move() 가 stop_check() 로 보는 이벤트
        self.stop_evt = threading.Event()
        self.robot.stop_event = self.stop_evt
        self.lock = threading.Lock()
        self.cmd = Cmd()               # 마지막 패킷을 매핑한 명령
        self.cmd_t = 0.0               # 그 패킷을 받은 시각 (monotonic). 오래되면 데드맨 해제로 본다
        self.stale = 0                 # 입력 끊김으로 데드맨을 강제 해제한 틱 수
        self.sent = 0
        self.ik_fail = 0
        self.homing = False          # go_home 이 노드를 spin 하는 동안 실행 루프는 쉰다
        self.home_request = False    # 그립 + X 두 번 → 실행 루프가 go_home 을 부른다
        self.home_count = 0
        self._last_home_tap = 0.0
        self._prev_home_btn = False
        self.state = "no_pose"
        if execute:   # 모든 속성 초기화 뒤 (spin 이 _on_joints 를 부른다)
            # 드라이버(auto_enable=false)는 /enable_flag true 를 받기 전까지 /joint_ctrl_single, /pos_cmd 를 전부 버린다.
            # (2026-10-29 실기: 스위치는 인식되는데 팔이 꼼짝도 안 했던 원인.) manual_teleop.py 와 같은 방식.
            from std_msgs.msg import Bool
            self._enable_pub = self.robot.node.create_publisher(Bool, "/enable_flag", 1)
            msg = Bool(); msg.data = True
            for _ in range(3):
                self._enable_pub.publish(msg)
                self.robot.spin(0.1)
            print("[robot] /enable_flag true 송신 (드라이버 모터 enable)", flush=True)
        self.alive = True            # close() 가 False 로 → 실행 루프가 끝난 뒤 rclpy 를 닫는다
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def close(self) -> None:
        """실행 루프를 먼저 끝내고 노드를 닫는다 (루프가 spin 하는 중에 shutdown 하면 죽는다)."""
        self.alive = False
        self.stop_evt.set()                 # 홈 이동 중이면 그 자리에 세우고 빠져나온다
        self._thread.join(timeout=5.0)
        try:
            self.robot.close()
        except Exception:
            pass

    def _on_joints(self, msg) -> None:
        if len(msg.position) >= 6:
            self.q_meas = list(msg.position[:6])
        if len(msg.position) >= 7:
            self.grip_meas = float(msg.position[6])
            if self.grip is None:
                self.grip = self.grip_meas

    def xyz(self):
        return self.robot.xyz()

    def outside(self, cur) -> bool:
        """작업 공간 밖(베이스에 붙은 자세)인가. 여기서는 engage 대신 스위치를 기다린다."""
        return math.hypot(cur[0], cur[1]) < MIN_RADIUS_M

    def go_home(self, home_mm: tuple[float, float, float] | None = None) -> tuple:
        """조작 시작 자세로 이동: 영점 자세 경유 → /pos_cmd 한 번(MOVE P 50 %), 그리퍼 열림.
        probe_ik.py 와 같은 순서 — 2026-10-27 실기에서 (250, 0, 205) 에 0.1 mm 오차로 도착.
        (/pos_cmd 스트리밍으로 영점에서 출발하면 초반 경유점이 도달 불가라 무시되다가 한 번에 튄다.)
        실행 루프보다 먼저 부르거나, 실행 루프 안에서(home_request) 부른다."""
        home = home_mm or self.home_mm
        x, y, z = (v / 1000.0 for v in home)
        with self.lock:
            self.cmd = Cmd(valid=self.cmd.valid, worn=self.cmd.worn)   # 이동 중 들어온 데드맨/축은 버린다
        self.stop_evt.clear()
        self.homing = True
        self.state = "homing"
        time.sleep(0.1)
        try:
            cur = self.robot.xyz()
            if cur is not None and cur[2] < Z_MAX - 0.01 and math.dist(cur, self.ZERO_XYZ) > 0.03:
                # 낮은 자세(보드 근처)에서 바로 영점 관절 이동을 하면 그리퍼 경로를 제어할 수 없다 → 먼저 수직으로 든다.
                # (top-down 으로 못 가는 자리면 펌웨어가 무시하고 move 는 1.5 s 뒤에 돌아온다)
                self.robot.move(cur[0], cur[1], Z_MAX, self.yaw, self._grip_cmd(), timeout=ZERO_LIFT_TIMEOUT_S)
            self._go_zero(GRIP_OPEN)
            got = self.robot.move(x, y, z, TOP_DOWN_YAW, GRIP_OPEN, timeout=30.0)
            self.grip = GRIP_OPEN
            self.target = None
            self.yaw = TOP_DOWN_YAW
            self.pitch = 0.0
            self.home_count += 1
            return got
        finally:
            self.homing = False

    @property
    def ZERO_XYZ(self):
        from place_calib import ZERO_XYZ
        return ZERO_XYZ

    def _go_zero(self, grip: float, speed: int = 10, seconds: float = 20.0) -> None:
        """place_calib.go_zero 와 같은 영점 관절 이동. 다른 점: Y(정지)로 중단할 수 있다 — 그 자리에 세우고 StopRequested."""
        from board_robot_calib import StopRequested
        end = time.monotonic() + seconds
        arrived_since = None
        while time.monotonic() < end:
            self._publish_joints([0.0] * 6, grip, speed)
            stop = time.monotonic() + 0.25
            while time.monotonic() < stop:
                self.robot.spin(0.02)
                if self.stop_evt.is_set():
                    if self.q_meas is not None:
                        self._publish_joints(self.q_meas, self._grip_cmd(), speed)
                    raise StopRequested()
            cur = self.robot.xyz()
            if cur is not None and math.dist(cur, self.ZERO_XYZ) < 0.003:
                arrived_since = arrived_since or time.monotonic()
                if time.monotonic() - arrived_since > 0.5:
                    break
            else:
                arrived_since = None

    def measured_yaw(self) -> float | None:
        """실제 관절로 FK 한 공구 yaw (rad). engage 때 여기서 시작해 점프가 없게 한다."""
        if self.q_meas is None:
            return None
        R = self.K.fk(self.q_meas)[:3, :3]
        return math.atan2(R[1, 0], R[0, 0])

    def measured_pitch(self) -> float | None:
        """실제 관절로 FK 한 공구 pitch (rad, ZYX RPY 의 pitch, |p| ≤ 90° 쪽 해). engage 때 여기서 시작한다."""
        if self.q_meas is None:
            return None
        R = self.K.fk(self.q_meas)[:3, :3]
        return -math.asin(max(-1.0, min(1.0, float(R[2, 0]))))

    def update(self, cmd: Cmd) -> None:
        """매핑된 명령 하나를 받는다 (패킷마다). 홈 스위치의 두 번 누름은 여기서 센다."""
        if cmd.stop:
            self.stop_evt.set()          # 홈 이동 중이면 Robot.move()/_go_zero() 가 그 자리에 선다
        elif not cmd.stale:
            self.stop_evt.clear()
        with self.lock:
            self.cmd = cmd
            self.cmd_t = time.monotonic()
            # 누르는 순간(엣지)만 센다. 앱이 누적 누름 횟수를 주면 cmd_handler 가 연결별 차분으로 바꿔 준다
            # (24 Hz 에서 짧은 탭도 안 놓친다). 한 패킷에 두 번 이상은 한 번으로 — 시간 간격은 패킷 사이에서만 잰다.
            if cmd.home_taps is not None:
                taps = min(1, max(0, int(cmd.home_taps)))
            else:
                taps = 1 if (cmd.home_btn and not self._prev_home_btn) else 0
                self._prev_home_btn = cmd.home_btn
            if taps:
                if not cmd.deadman:
                    self._last_home_tap = 0.0
                else:
                    now = time.monotonic()
                    if now - self._last_home_tap <= DOUBLE_TAP_S:
                        self.home_request = True
                        self._last_home_tap = 0.0
                    else:
                        self._last_home_tap = now

    def current(self) -> Cmd:
        """실행 루프용: 입력이 끊겼으면 전부 놓은 것으로 본다."""
        with self.lock:
            cmd, t = self.cmd, self.cmd_t
        if time.monotonic() - t > INPUT_TIMEOUT_S:
            if cmd.deadman:
                self.stale += 1
            return Cmd(valid=False, worn=cmd.worn, stale=True)
        return cmd

    def _grip_cmd(self) -> float:
        """보낼 그리퍼 폭: 명령값(첫 피드백으로 초기화) → 없으면 측정값 → 그것도 없으면 열림."""
        if self.grip is not None:
            return self.grip
        if self.grip_meas is not None:
            return self.grip_meas
        return GRIP_OPEN

    def _publish_joints(self, q, grip: float, speed: int | None = None) -> None:
        m = self.JointState()
        m.name = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "gripper"]
        m.position = [float(v) for v in q] + [float(grip)]
        m.velocity = [0.0] * 6 + [float(self.joint_speed if speed is None else speed)]
        self.joint_pub.publish(m)
        self.sent += 1

    def _hold(self) -> None:
        """지금 자세를 목표로 다시 보내 그 자리에 세운다 (그리퍼는 현재 명령 폭 그대로)."""
        if self.ctrl == "joint":
            if self.q_meas is not None:
                self._publish_joints(self.q_meas, self._grip_cmd())
        else:
            self.robot.hold_here()

    def _loop(self) -> None:
        due = time.monotonic()
        while self.alive:
            if self.homing:
                time.sleep(0.05)
                due = time.monotonic()
                continue
            self.robot.spin(0.005)
            due += self.dt
            time.sleep(max(0.0, due - time.monotonic()))
            cur = self.robot.xyz()
            if cur is None:
                self.state = "no_pose"
                continue
            if not self.execute:
                self.state = "outside" if self.outside(cur) else "idle"
                self.home_request = False
                continue
            cmd = self.current()
            deadman, stop = cmd.deadman, cmd.stop
            open_held, close_held = cmd.open, cmd.close
            with self.lock:
                home_request, self.home_request = self.home_request, False
            if stop:
                self._hold()
                self.stop_latched = True
                self.state = "stopped"
                self.target = None
                continue
            if self.outside(cur):
                # 영점 자세 등: 움직이지 않고 스위치만 기다린다
                self.target = None
                self.state = "outside"
                if home_request:
                    print(f"\n[robot] 스위치(그립+X 두 번): 영점 경유 → {self.home_mm} mm 로 이동", flush=True)
                    try:
                        got = self.go_home()
                        print(f"[robot] 도착 {tuple(round(v * 1000, 1) for v in got)} mm", flush=True)
                    except Exception as exc:
                        print(f"\n[robot] 홈 이동 실패: {type(exc).__name__} {exc}", flush=True)
                    due = time.monotonic()
                continue
            if not deadman:
                if not cmd.stale:
                    self.stop_latched = False       # 실제로 그립을 놓은 패킷이 와야 풀린다 (입력 끊김으로는 안 풀림)
                if self.target is not None:
                    self._hold()                    # 놓는 순간 한 번: 앞서 나간 목표를 버리고 지금 자리에 세운다
                self.target = None
                self.state = "idle"
                continue
            if self.stop_latched:
                continue
            self.state = "engaged"
            lo, hi = YAW_LO, YAW_HI
            # 그리퍼: 누르고 있는 동안 서서히 (명령 폭은 첫 피드백으로 초기화했고, 측정값으로 덮어쓰지 않는다 —
            # 물건을 쥔 채 다시 engage 해도 쥔 힘이 풀리지 않게)
            grip = self._grip_cmd()
            if open_held and not close_held:
                grip = min(GRIP_MAX, grip + GRIP_RATE * self.dt)
            elif close_held and not open_held:
                grip = max(GRIP_MIN, grip - GRIP_RATE * self.dt)
            self.grip = grip
            if self.target is None:
                self.target = list(cur)
                self.q_cmd = list(self.q_meas) if self.q_meas is not None else None
                yaw_now = self.measured_yaw()
                if yaw_now is not None:
                    # atan2 는 (-π, π] 라 180° 근처에서 -180° 로 튄다 → YAW_CENTER 기준 ±180° 로 되감은 뒤 범위로 자른다
                    d = yaw_now - YAW_CENTER
                    self.yaw = min(hi, max(lo, YAW_CENTER + math.atan2(math.sin(d), math.cos(d))))
                pitch_now = self.measured_pitch()
                if pitch_now is not None:
                    self.pitch = min(PITCH_HI, max(PITCH_LO, pitch_now))
            prev = list(self.target)
            prev_yaw = self.yaw
            prev_pitch = self.pitch
            # 기울임: 왼쪽 스틱 앞/뒤 (Cmd.pitch) 를 적분, PITCH_LO~PITCH_HI 로 제한 (관절 한계는 아래 IK 가 거른다)
            self.pitch = min(PITCH_HI, max(PITCH_LO, self.pitch + cmd.pitch * self.pitch_rate * self.dt))
            # 회전: 왼쪽 스틱 (Cmd.yaw) 을 적분, YAW_LO~YAW_HI 로 제한 (관절 한계는 아래 IK 가 거른다)
            self.yaw = min(hi, max(lo, self.yaw + cmd.yaw * self.yaw_rate * self.dt))
            if self.yaw_button and stop is False and cmd.home_btn:   # (옵션) 버튼 왕복 회전
                y = self.yaw + self.yaw_dir * self.yaw_rate * self.dt
                if y >= hi or y <= lo:
                    self.yaw_dir = -self.yaw_dir
                    y = min(hi, max(lo, y))
                self.yaw = y
            # 이동: Cmd.fwd/side/up (-1..1) × 속도
            t = self.target
            t[0] += cmd.fwd * self.speed * self.dt
            t[1] += cmd.side * self.speed * self.dt
            t[2] += cmd.up * self.speed * self.dt
            # 목표가 실제 자세보다 LEAD_MAX_M 이상 앞서면 끌어당긴다 (손·고정물에 막힌 팔을 계속 밀지 않고,
            # 걸림이 풀렸을 때 밀린 만큼 한꺼번에 가지 않게)
            lead = math.dist(t, cur)
            if lead > LEAD_MAX_M:
                for i in range(3):
                    t[i] = cur[i] + (t[i] - cur[i]) * LEAD_MAX_M / lead
            # 안전 한계: 반경(안·밖)·높이. 경계는 직전 목표를 포함하도록 넓혀서, 경계 밖에서 engage 해도
            # 한 틱에 경계로 튀지 않고 "더 나가지만 못하게" 한다 (안으로는 자유롭게 돌아온다).
            r_prev = math.hypot(prev[0], prev[1])
            r_hi, r_lo = max(SAFE_RADIUS_M, r_prev), min(MIN_RADIUS_M + 0.010, r_prev)
            r = math.hypot(t[0], t[1])
            if r > r_hi:
                t[0] *= r_hi / r
                t[1] *= r_hi / r
            elif r < r_lo and r > 1e-6:
                t[0] *= r_lo / r
                t[1] *= r_lo / r
            t[2] = min(max(Z_MAX, prev[2]), max(min(Z_MIN, prev[2]), t[2]))
            if self.ctrl == "pos":
                self.robot._publish(t[0], t[1], t[2], self.yaw, self.grip)
                self.sent += 1
                continue
            if self.q_cmd is None:
                continue
            pose = lambda yaw, pitch: self.K.pose(t[0] * 1000.0, t[1] * 1000.0, t[2] * 1000.0, pitch=pitch, yaw=yaw)
            q, ok = self.K.ik(pose(self.yaw, self.pitch), self.q_cmd, iters=30)
            if not ok and (self.yaw != prev_yaw or self.pitch != prev_pitch):
                # 회전·기울임이 관절 한계에 걸렸을 때: 자세만 되돌리고 이동은 살린다 (스틱을 밀고 있어도 이동이 멎지 않게)
                self.yaw, self.pitch = prev_yaw, prev_pitch
                q, ok = self.K.ik(pose(self.yaw, self.pitch), self.q_cmd, iters=30)
            if not ok:
                self.ik_fail += 1
                self.target = prev          # 못 가는 목표(관절 한계 포함)는 되돌린다
                self.yaw, self.pitch = prev_yaw, prev_pitch
                self._publish_joints(self.q_cmd, self.grip)   # 마지막 가능한 자세를 다시 보낸다 (그리퍼는 계속 움직인다)
                continue
            self.q_cmd = list(q)
            self._publish_joints(q, self.grip)

class State:
    def __init__(self) -> None:
        self.t0 = time.monotonic()
        self.packets = 0
        self.last_packet_at = 0.0
        self.first_packet_at = 0.0
        self.last: dict = {}
        self.last_cmd: Cmd = Cmd()
        self.unknown = 0
        self.last_event_id = None
        self.trial_active = False
        self.trial_started_at = 0.0
        self.engaged_s = 0.0
        self.input_s = 0.0
        self.video_clients = 0
        self.video_sent = 0
        self.cmd_clients = 0
        self.status_sent = 0
        self.status_seq = 0
        self.bad = 0
        import secrets
        self.challenge = secrets.token_hex(4)
        self.challenge_seen = False


def find_ocams_device(pref: str = "auto") -> str:
    """oCamS 캡처 노드(/dev/videoN) 를 찾는다. pref 가 실제 경로면 그대로 쓴다.
    (2026-10-29: 카메라가 USB 에서 다시 잡히며 /dev/video0 → /dev/video1 로 바뀌어 서버가 못 열었다.)
    uvcvideo 는 카메라마다 노드를 2개 만든다 — index 0 이 영상, index 1 은 메타데이터."""
    if pref != "auto":
        return pref
    found = []
    for d in sorted(pathlib.Path("/sys/class/video4linux").glob("video*")):
        try:
            name = (d / "name").read_text().strip()
            idx = int((d / "index").read_text().strip() or 0)
        except OSError:
            continue
        if "ocam" in name.lower() and idx == 0:
            found.append(f"/dev/{d.name}")
    if found:
        return found[0]
    print("oCamS 를 /sys/class/video4linux 에서 못 찾았다 — /dev/video0 로 시도 (USB 연결 확인)", file=sys.stderr, flush=True)
    return "/dev/video0"


async def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1", help="앱은 adb reverse(루프백)로 붙는다. Wi-Fi 로 받으려면 0.0.0.0")
    ap.add_argument("--video-port", type=int, default=8765)
    ap.add_argument("--cmd-port", type=int, default=8766)
    ap.add_argument("--device", default="auto",
                    help="카메라 장치. 기본 auto = /sys/class/video4linux 에서 oCamS 캡처 노드를 찾는다 (USB 재인식으로 번호가 바뀌어도 됨)")
    ap.add_argument("--fps", type=float, default=30.0)
    ap.add_argument("--quality", type=int, default=70)
    ap.add_argument("--scale", type=float, default=0.5, help="송신 해상도 배율 (0.5 → 640x360)")
    ap.add_argument("--gamma", type=float, default=0.55)
    ap.add_argument("--no-undistort", action="store_true")
    ap.add_argument("--no-video", action="store_true", help="카메라·영상 서버 없이 (로봇 경로 테스트용)")
    ap.add_argument("--status-hz", type=float, default=10.0)
    ap.add_argument("--ros", action="store_true", help="/end_pose 를 읽어 Status 에 싣는다")
    ap.add_argument("--execute", action="store_true", help="deadman + axis 로 관절 목표를 보낸다 (--ros 필요)")
    ap.add_argument("--speed-mm-s", type=float, default=20.0, help="axis=1 일 때 속도")
    ap.add_argument("--rate-hz", type=float, default=30.0)
    ap.add_argument("--ctrl", choices=["joint", "pos"], default="joint",
                    help="joint: IK → /joint_ctrl_single 스트리밍 (부드러움). pos: /pos_cmd 스트리밍 (떨림)")
    ap.add_argument("--joint-speed", type=int, default=20, help="관절 모드 MOVE J 속도 %% (1~100)")
    ap.add_argument("--record", default="")
    ap.add_argument("--home", default="", help="시작 전에 이 자세(mm, 'x,y,z')로 이동. 예: 250,0,205 (★ 팔이 움직인다)")
    ap.add_argument("--home-pose", default="250,0,205",
                    help="스위치(그립+X 두 번)로 올라갈 조작 시작 자세 (mm, 'x,y,z')")
    ap.add_argument("--yaw-deg-s", type=float, default=30.0, help="왼쪽 스틱 끝까지 밀었을 때 그리퍼 회전 속도 (deg/s)")
    ap.add_argument("--pitch-deg-s", type=float, default=30.0, help="왼쪽 스틱 앞/뒤 끝까지 밀었을 때 그리퍼 기울임 속도 (deg/s, 범위 ±45°)")
    ap.add_argument("--yaw-axis", default="axis_yaw",
                    help="(v0.3 manual_input 패킷에서만) 회전으로 쓸 필드 이름. none 이면 회전 없음")
    ap.add_argument("--yaw-button", action="store_true",
                    help="(옵션) 홈 스위치 버튼(X)을 누르고 있는 동안 그리퍼 왕복 회전")
    ap.add_argument("--invert", default="",
                    help="방향을 뒤집을 축, 쉼표 구분: fwd,side,up,yaw,pitch  (예: --invert side)")
    ap.add_argument("--require-worn", action="store_true",
                    help="헤드셋을 쓰고 있을 때(headset_worn)만 데드맨을 인정")
    ap.add_argument("--mode", default="manual", help="Status.mode 로 보낼 문자열")
    ap.add_argument("--state", default="ready", help="Status.state 로 보낼 문자열 (--ros 면 로봇 상태로 대체)")
    args = ap.parse_args()
    sign = {k: 1.0 for k in ("fwd", "side", "up", "yaw", "pitch")}  # v0.4 원시 스틱용
    sign["side"] = -1.0      # 기본: 스틱 오른쪽 → 로봇 -y (로봇의 오른쪽)
    sign["yaw"] = -1.0       # 기본: 스틱 오른쪽 → 시계방향 (yaw 감소)
    sign_v03 = {k: 1.0 for k in sign}                               # v0.3 패킷은 앱이 이미 로봇 축으로 준다 (검증된 그대로)
    for k in filter(None, (v.strip() for v in args.invert.split(","))):
        if k not in sign:
            print(f"--invert: 모르는 축 {k!r} (fwd,side,up,yaw,pitch 중에서)", file=sys.stderr)
            return 2
        sign[k] *= -1.0
        sign_v03[k] *= -1.0

    stamp = _dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    rec_path = pathlib.Path(args.record) if args.record else LOG_DIR / f"baseline_packets_{stamp}.jsonl"
    rec_path.parent.mkdir(parents=True, exist_ok=True)
    rec = open(rec_path, "w", encoding="utf-8")
    print(f"패킷 기록: {rec_path}", flush=True)

    # -- 카메라 ---------------------------------------------------------------
    source = None
    if not args.no_video:
        und = None
        if not args.no_undistort:
            from undistort import Undistorter
            und = Undistorter.from_config()
        args.device = find_ocams_device(args.device)
        source = CameraSource(args.device, args.scale, args.quality, args.fps, args.gamma, und)
        source.start()
        for _ in range(100):
            if source.read() is not None:
                break
            await asyncio.sleep(0.05)
        if source.read() is None:
            print("카메라 프레임 없음. 다른 프로그램이 /dev/video0 을 쓰고 있는지 확인.", file=sys.stderr)
            return 1
        w, h = source.frame_size
        print(f"카메라 {args.device} → {w}x{h} JPEG q{args.quality} {args.fps:.0f}fps, "
              f"프레임당 {len(source.read())/1024:.0f} KB, 왜곡보정 {'켬' if und else '끔'}", flush=True)

    # -- 로봇 -----------------------------------------------------------------
    bridge = None
    if args.ros:
        home_pose = tuple(float(v) for v in args.home_pose.split(","))
        bridge = RobotBridge(args.execute, args.speed_mm_s, args.rate_hz, args.ctrl, args.joint_speed, home_pose,
                             args.yaw_deg_s, args.yaw_button, args.pitch_deg_s)
        for _ in range(60):
            if bridge.xyz() is not None:
                break
            await asyncio.sleep(0.05)
        p = bridge.xyz()
        print(f"ROS: /end_pose {'수신 ' + str(tuple(round(v, 4) for v in p)) if p else '아직 없음 (드라이버 켜져 있나?)'}"
              f"  실행={'켬 (★ 팔이 움직인다)' if args.execute else '끔'}  제어={args.ctrl}"
              + (f" 관절속도 {args.joint_speed}%" if args.ctrl == "joint" else "")
              + f"  스위치 자세 {home_pose} mm  회전 {args.yaw_deg_s:.0f}°/s  기울임 {args.pitch_deg_s:.0f}°/s (±45°)  부호 v0.4 {sign} / v0.3 {sign_v03}", flush=True)
        if args.home:
            home = tuple(float(v) for v in args.home.split(","))
            print(f"시작 자세로 이동: {home} mm ...", flush=True)
            got = await asyncio.get_running_loop().run_in_executor(None, bridge.go_home, home)
            print(f"  도착: {tuple(round(v * 1000, 1) for v in got)} mm", flush=True)
    elif args.execute:
        print("--execute 는 --ros 와 함께 써야 한다.", file=sys.stderr)
        return 2

    st = State()
    last_frame_t = {"t": time.monotonic(), "n": 0}

    # rclpy.init() 이 SIGTERM 핸들러를 자기 것으로 바꿔 kill 로는 안 죽는다 (카메라를 계속 쥔다).
    # 그래서 SIGTERM/SIGINT 를 받으면 보고 루프를 끊어 정상 종료시킨다.
    import signal
    loop = asyncio.get_running_loop()
    stop_evt = asyncio.Event()
    for sig in (signal.SIGTERM, signal.SIGINT):
        loop.add_signal_handler(sig, stop_evt.set)

    # -- 영상 서버 (8765) -----------------------------------------------------
    async def video_handler(conn):
        peer = getattr(conn, "remote_address", ("?",))[0]
        st.video_clients += 1
        print(f"\n[video] 연결됨 {peer} (총 {st.video_clients})", flush=True)
        last = None
        closed = asyncio.ensure_future(conn.wait_closed())
        try:
            # 연결이 닫히거나 종료 신호가 오면 빠져나온다 (안 그러면 serve() 의 종료가 이 핸들러를 영원히 기다린다)
            while not stop_evt.is_set() and not closed.done():
                data = source.read() if source is not None else None
                if data is not None and data is not last:
                    await conn.send(data)
                    last = data
                    st.video_sent += 1
                await asyncio.sleep(1.0 / args.fps)
        except Exception as exc:
            print(f"\n[video] 끊김 {peer}: {type(exc).__name__} {exc}", flush=True)
        finally:
            closed.cancel()
            st.video_clients -= 1

    # -- 명령 서버 (8766) -----------------------------------------------------
    def status_payload() -> dict:
        now = time.monotonic()
        xyz = bridge.xyz() if bridge else None
        # 앱 문자열 테이블에 "manual_input" 바로 옆에 "manual_status" 가 있다 → 앱이 기대하는 type.
        # ("status" 로 보냈을 때 앱이 무시해 deadman 이 한 번도 켜지지 않았다, 2026-10-27)
        # 앱 Status 클래스 필드 (메타데이터 파싱, 2026-10-27):
        #   type, challenge, mode, state, reason, camera_fresh, event_ack, trial_active,
        #   elapsed_s, engaged_s, input_s, x_m, y_m, z_m
        # 앱은 InputPacket.challenge 에 받은 challenge 를 되돌려 보낸다 → 파싱 확인용.
        st.status_seq += 1
        return {
            "type": "manual_status",
            "protocol": 1,
            "sequence": st.status_seq,
            "challenge": st.challenge,
            "mode": args.mode,
            "state": bridge.state if bridge else args.state,
            "reason": "grip + X twice -> home" if bridge and bridge.state == "outside" else "",
            "timestamp_ms": int(time.time() * 1000),
            "camera_fresh": (now - last_frame_t["t"]) < FRESH_S,
            "event_ack": st.last_event_id,
            "trial_active": st.trial_active,
            "elapsed_s": round(now - st.trial_started_at, 3) if st.trial_active else 0.0,
            "engaged_s": round(st.engaged_s, 3),
            "input_s": round(st.input_s, 3),
            "x_m": xyz[0] if xyz else 0.0,
            "y_m": xyz[1] if xyz else 0.0,
            "z_m": xyz[2] if xyz else 0.0,
            "yaw_deg": round(math.degrees(bridge.yaw), 1) if bridge else 0.0,
            "pitch_deg": round(math.degrees(bridge.pitch), 1) if bridge else 0.0,
        }

    async def cmd_handler(conn):
        peer = getattr(conn, "remote_address", ("?",))[0]
        st.cmd_clients += 1
        print(f"\n[cmd] 연결됨 {peer} (총 {st.cmd_clients})", flush=True)

        async def send_status():
            try:
                while True:
                    await conn.send(json.dumps(status_payload()))
                    st.status_sent += 1
                    await asyncio.sleep(1.0 / args.status_hz)
            except Exception:
                pass

        task = asyncio.create_task(send_status())
        prev_t = None
        prev_taps = None            # 이 연결의 누적 X 누름 횟수 (연결마다 따로 → 두 클라이언트가 섞여도 가짜 탭이 없다)
        try:
            async for raw in conn:
                now = time.monotonic()
                text = raw if isinstance(raw, str) else raw.decode("utf-8", "replace")
                if rec.closed:          # 종료 중 (rec 닫힌 뒤 들어온 패킷)
                    break
                rec.write(text.rstrip("\n") + "\n")
                try:
                    pkt = json.loads(text)
                    if not isinstance(pkt, dict):
                        raise ValueError("not an object")
                except ValueError as exc:
                    st.bad += 1
                    if st.bad <= 5:
                        print(f"\n[cmd] JSON 아님 ({exc}): {text[:200]}", flush=True)
                    continue
                st.packets += 1
                if st.first_packet_at == 0.0:
                    st.first_packet_at = now
                    print(f"\n[cmd] 첫 패킷 type={pkt.get('type')!r} app_version={pkt.get('app_version')!r} "
                          f"키: {sorted(pkt.keys())}", flush=True)
                    print(f"[cmd] 첫 패킷: {text[:300]}", flush=True)
                cmd = map_packet(pkt, sign, args.require_worn, args.yaw_axis, sign_v03)
                if cmd is not None and cmd.home_taps is not None:
                    raw_taps = cmd.home_taps
                    cmd = dataclasses.replace(cmd, home_taps=0 if prev_taps is None else max(0, raw_taps - prev_taps))
                    prev_taps = raw_taps
                if cmd is None:
                    st.unknown += 1
                    if st.unknown <= 3:
                        print(f"\n[cmd] 모르는 패킷 type={pkt.get('type')!r} — 무시", flush=True)
                    continue
                if prev_t is not None:
                    dt = now - prev_t
                    if cmd.deadman:
                        st.engaged_s += dt
                    if any(abs(v) > 0.05 for v in (cmd.fwd, cmd.side, cmd.up, cmd.yaw, cmd.pitch)):
                        st.input_s += dt
                prev_t = now
                st.last_packet_at = now
                st.last = pkt
                st.last_cmd = cmd
                if not st.challenge_seen and pkt.get("challenge") == st.challenge:
                    st.challenge_seen = True
                    print(f"\n[cmd] 앱이 Status 를 파싱함: challenge {st.challenge!r} 되돌아옴 (seq {pkt.get('sequence')})",
                          flush=True)
                ev = pkt.get("event_id")
                if ev is not None and ev != st.last_event_id and pkt.get("trial_event"):
                    st.last_event_id = ev
                    st.trial_active = not st.trial_active
                    if st.trial_active:
                        st.trial_started_at = now
                    print(f"\n[cmd] trial_event={pkt.get('trial_event')!r} id={ev} → trial_active={st.trial_active}",
                          flush=True)
                if bridge is not None:
                    bridge.update(cmd)
        except Exception as exc:
            print(f"\n[cmd] 끊김 {peer}: {type(exc).__name__} {exc}", flush=True)
        finally:
            task.cancel()
            st.cmd_clients -= 1
            st.last_cmd = Cmd()
            if bridge is not None:
                bridge.update(Cmd())
            if not rec.closed:
                rec.flush()

    async def report():
        while not stop_evt.is_set():
            await asyncio.sleep(1.0)
            n = source.frames if source is not None else 0
            if n != last_frame_t["n"]:
                last_frame_t["t"] = time.monotonic()
                last_frame_t["n"] = n
            p, c = st.last, st.last_cmd
            age = time.monotonic() - st.last_packet_at if st.last_packet_at else None
            # 매핑 결과: 이동 3축 + 회전, 플래그 D 데드맨 S 정지 O 열기 C 닫기 X 홈버튼 T 트리거z V 컨트롤러 W 착용
            ax = f"fwd{c.fwd:+.2f} side{c.side:+.2f} up{c.up:+.2f} yaw{c.yaw:+.2f} pit{c.pitch:+.2f}"
            flags = "".join(ch if v else "." for ch, v in
                            (("D", c.deadman), ("S", c.stop), ("O", c.open), ("C", c.close), ("X", c.home_btn),
                             ("T", c.zmode), ("V", c.valid), ("W", c.worn)))
            cur = ""
            xyz = bridge.xyz() if bridge else None
            rob = (f"  robot {bridge.state}({xyz[0]*1000:.0f},{xyz[1]*1000:.0f},{xyz[2]*1000:.0f})mm yaw{math.degrees(bridge.yaw):.0f} pitch{math.degrees(bridge.pitch):+.0f} grip{(bridge.grip_meas or 0)*1000:.0f} sent{bridge.sent} ikfail{bridge.ik_fail} stale{bridge.stale} home{bridge.home_count}"
                   if xyz else ("  robot(-)" if bridge else ""))
            head = (f"\r[{time.monotonic()-st.t0:6.0f}s] cam{n} video:{st.video_clients}/{st.video_sent}"
                    f"  cmd:{st.cmd_clients} pk{st.packets} st{st.status_sent}")
            tail = f"  {ax} [{flags}]{cur}  age {age:.1f}s" if age is not None else "  (패킷 없음)"
            sys.stdout.write(head + tail + rob + "      ")
            sys.stdout.flush()

    import websockets
    print(f"대기: 영상 ws://{args.host}:{args.video_port}  명령 ws://{args.host}:{args.cmd_port}", flush=True)
    print(f"헤드셋: adb reverse tcp:{args.video_port} tcp:{args.video_port}; "
          f"adb reverse tcp:{args.cmd_port} tcp:{args.cmd_port}", flush=True)
    print(f"      adb shell monkey -p {PKG} -c android.intent.category.LAUNCHER 1\n", flush=True)
    async with websockets.serve(video_handler, args.host, args.video_port, max_size=2 ** 22), \
            websockets.serve(cmd_handler, args.host, args.cmd_port, max_size=2 ** 20):
        try:
            await report()
        except (KeyboardInterrupt, asyncio.CancelledError):
            pass
        finally:
            if source is not None:
                source.stop.set()
            if bridge is not None:
                bridge.close()
            rec.close()
            print(f"\n수신 패킷 {st.packets}, JSON 오류 {st.bad}, 영상 전송 {st.video_sent}, "
                  f"상태 전송 {st.status_sent}", flush=True)
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(asyncio.run(main()))
    except KeyboardInterrupt:
        print()
