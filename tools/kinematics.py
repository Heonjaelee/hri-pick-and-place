"""Piper 팔 기구학 — 순기구학(FK), 역기구학(IK), 관절 한계.

DH 값은 piper_sdk.kinematics.piper_fk 와 같다 (펌웨어가 /end_pose 를 계산하는 값, 수정 DH).
영점 자세 FK = (56.1, 0.0, 213.3) mm 로 실제 /end_pose 와 일치한다.

IK 는 수치 해법(감쇠 최소제곱)이다. numpy 만 쓴다 — 가상환경의 scipy 가 numpy 2.x 와
맞지 않아 import 가 안 된다 (2026-10-20 확인). 시작값(seed)에서 가까운 해를 찾으므로
지금 자세를 seed 로 주면 관절을 덜 움직이는 해가 나온다.

단위: 위치 mm, 각도 rad.
"""
from __future__ import annotations

import math

import numpy as np

A = (0.0, 0.0, 285.03, -21.98, 0.0, 0.0)
ALPHA = (0.0, -math.pi / 2, 0.0, math.pi / 2, -math.pi / 2, math.pi / 2)
THETA0 = (0.0, -math.pi * 172.22 / 180, -102.78 / 180 * math.pi, 0.0, 0.0, 0.0)
D = (123.0, 0.0, 0.0, 250.75, 0.0, 91.0)

# URDF (piper_description.xacro) 관절 한계
Q_MIN = np.radians([-150.0, 0.0, -170.0, -100.0, -70.0, -120.0])
Q_MAX = np.radians([150.0, 180.0, 0.0, 100.0, 70.0, 120.0])


def _link(alpha: float, a: float, theta: float, d: float) -> np.ndarray:
    ca, sa, ct, st = math.cos(alpha), math.sin(alpha), math.cos(theta), math.sin(theta)
    return np.array([[ct, -st, 0.0, a],
                     [st * ca, ct * ca, -sa, -sa * d],
                     [st * sa, ct * sa, ca, ca * d],
                     [0.0, 0.0, 0.0, 1.0]])


def fk(q) -> np.ndarray:
    """관절(rad 6개) → 플랜지 4x4 (위치 mm). /end_pose 와 같은 기준."""
    T = np.eye(4)
    for i in range(6):
        T = T @ _link(ALPHA[i], A[i], float(q[i]) + THETA0[i], D[i])
    return T


def rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """/pos_cmd 의 roll, pitch, yaw → 회전행렬 (ZYX: Rz(yaw) Ry(pitch) Rx(roll))."""
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                              math.sin(pitch), math.cos(yaw), math.sin(yaw))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def quat_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    """쿼터니언 → 회전행렬. /end_pose 의 orientation (드라이버가 scipy 'xyz' 로 만든 것)."""
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rot_angle_deg(Ra: np.ndarray, Rb: np.ndarray) -> float:
    """두 회전 사이의 각도 (deg)."""
    c = (np.trace(Ra.T @ Rb) - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def pose(x: float, y: float, z: float, roll: float = math.pi, pitch: float = 0.0,
         yaw: float = math.pi / 2) -> np.ndarray:
    """목표 4x4. 기본 자세는 지금 쓰는 TOP_DOWN_RPY (공구가 정확히 아래)."""
    T = np.eye(4)
    T[:3, :3] = rpy_matrix(roll, pitch, yaw)
    T[:3, 3] = (x, y, z)
    return T


def _rotvec(R: np.ndarray) -> np.ndarray:
    """회전행렬 → 회전벡터 (rad)."""
    c = max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0))
    ang = math.acos(c)
    if ang < 1e-9:
        return np.zeros(3)
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    s = math.sin(ang)
    if abs(s) < 1e-6:                       # 180° 근처
        w = np.sqrt(np.maximum((np.diag(R) + 1.0) / 2.0, 0.0))
        i = int(np.argmax(w))
        w[(i + 1) % 3] = math.copysign(w[(i + 1) % 3], R[i, (i + 1) % 3] + R[(i + 1) % 3, i])
        w[(i + 2) % 3] = math.copysign(w[(i + 2) % 3], R[i, (i + 2) % 3] + R[(i + 2) % 3, i])
        return w / np.linalg.norm(w) * ang
    return v / (2.0 * s) * ang


def pose_error(T: np.ndarray, target: np.ndarray, rot_weight: float = 100.0) -> np.ndarray:
    """(위치 오차 mm 3개, 자세 오차 rad×rot_weight 3개). 1 rad 를 100 mm 로 본다."""
    dp = T[:3, 3] - target[:3, 3]
    dr = _rotvec(target[:3, :3].T @ T[:3, :3]) * rot_weight
    return np.concatenate([dp, dr])


def ik(target: np.ndarray, seed, iters: int = 200, tol_mm: float = 0.05,
       tol_deg: float = 0.05) -> tuple[np.ndarray, bool]:
    """target 4x4 를 만드는 관절 → (q, 성공). seed 에서 가장 가까운 해를 찾는다.

    감쇠 최소제곱(Levenberg–Marquardt) + 관절 한계 안으로 자르기.
    """
    q = np.clip(np.asarray(seed, float), Q_MIN, Q_MAX)
    lam = 1.0
    err = pose_error(fk(q), target)
    cost = float(err @ err)
    for _ in range(iters):
        J = np.empty((6, 6))
        h = 1e-6
        for j in range(6):
            dq = np.zeros(6)
            dq[j] = h
            J[:, j] = (pose_error(fk(q + dq), target) - err) / h
        step = np.linalg.solve(J.T @ J + lam * np.eye(6), -J.T @ err)
        q_new = np.clip(q + step, Q_MIN, Q_MAX)
        err_new = pose_error(fk(q_new), target)
        cost_new = float(err_new @ err_new)
        if cost_new < cost:
            q, err, cost = q_new, err_new, cost_new
            lam = max(lam * 0.3, 1e-6)
        else:
            lam *= 10.0
        if (np.linalg.norm(err[:3]) < tol_mm
                and math.degrees(np.linalg.norm(err[3:]) / 100.0) < tol_deg):
            return q, True
        if lam > 1e8:
            break
    ok = (np.linalg.norm(err[:3]) < 0.5
          and math.degrees(np.linalg.norm(err[3:]) / 100.0) < 0.5)
    return q, ok


def comfortable_yaw(x: float, y: float) -> float:
    """위에서 내려볼 때 관절 6 이 0° 근처가 되는 yaw. (yaw = 180° + 방위각)

    지금 고정값 yaw 90° 는 관절 6 을 85~107° 에 둔다 (한계 120°).
    그리퍼는 대칭이라 yaw 와 yaw+180° 는 손가락 위치가 같다.
    """
    yaw = math.pi + math.atan2(y, x)
    return math.atan2(math.sin(yaw), math.cos(yaw))


def limit_margin_deg(q) -> np.ndarray:
    """관절마다 가까운 한계까지 남은 각도 (deg)."""
    q = np.asarray(q, float)
    return np.degrees(np.minimum(q - Q_MIN, Q_MAX - q))
