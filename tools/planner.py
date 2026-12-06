#!/usr/bin/env python3
"""경로 계획기 — 작업환경 스냅샷을 보고 그리퍼 접근 방향과 경로를 정한다.

사용자 요구 (2026-10-20):
    1. 모든 말의 높이는 같다고 보고 경로 계산은 로봇 쪽에서 한다.
    2. pick 이전에 작업환경을 저장하고 그걸로 경로와 그리퍼 접근 방향을 정한다.
    3. 경로·접근 방향은 관절 각도를 많이 쓰지 않는 편한 자세로.
    4. 장애물에 충돌하지 않으면 자유롭게 이동해도 된다.
    5. 말 높이가 같으니 말의 윗부분을 잡아도 된다.

구조
    근접 구간 (말 바로 위) — 수직으로만 오르내린다. 경계 높이(플랜지):
        빈 그리퍼 190 mm (손가락 끝이 말 위 6 mm)
        들고 있음 190 mm (2026-11-03: 이웃이 60 mm 안이면 225 mm 로 올리던 규칙을 뺐다.
            높이는 관절 5 여유를 깎고 — r 280 에서 190 mm 13.7°, 225 mm 5.6° — 충돌은 어차피 검사한다.)
        놓은 뒤 195 mm
    자유 구간 — 관절 공간 직선 보간 (관절 이동 최소). 1° 간격으로 순기구학을 짚어 충돌 검사.
        막히면 들어 올린 경유 자세 → 옆으로 비킨 경유 자세 → 거부.
        들어 올리는 높이는 넘는 데 필요한 만큼만: 들고 있으면 집는 높이 + 말 높이 + CLEAR_MM (Planner._via_heights).
        ★ 2026-10-22 실측 (tools/path_probe.py, results/path_probe_20261022_15*.jsonl):
          /pos_cmd 한 번 보내기는 관절 보간이 아니다. 관절들이 같이 출발·도착하지만 중간 진행이
          관절마다 달라 (예: 관절 1 이 50% 에 0.49 s, 관절 2 는 0.73 s) 플랜지가 관절 보간 경로에서
          최대 41 mm 옆으로 벗어났다 (두 번 반복 ±2 mm). 높이 최저점은 예측과 2 mm 이내.
          관절 6 은 늦게 시작해 늦게 끝난다 (0.24 → 1.19 s).
          → 자유 구간은 관절 궤적을 촘촘히 스트리밍한다 (Robot.stream_joints, 2단계).
            같은 5개 이동에서 관절 직선과의 차이 최대 2.2 mm (path_probe_20261022_154522_stream.jsonl).
    접근 방향 — 손가락 축 각도 φ (YAW_STEP 간격) 마다 yaw = φ+90° / φ+270° 로 IK →
        한계 밖·수직 구간 충돌 제외 → 비용이 가장 낮은 것.
    비용 — (관절 한계 여유 부족, 충돌 여유 부족(10 mm 기준), 가중 관절 이동량) 순서로 비교.

충돌 모델 (로봇 좌표, mm. 보드면 z = BOARD_Z)
    말: 원기둥 지름 PIECE_D, 높이 PIECE_H.  보드: 평면.
    로봇: 그리퍼 몸체(link6+gripper_base)와 손가락 둘을 구간별 상자로 (URDF 메시에서 뽑은 값),
          들고 있는 말은 원기둥. 표면을 SAMPLE_MM 간격 점으로 찍어 CLEAR_MM 여유를 본다.
    손목(link5) 위쪽은 아래를 향한 자세에서 플랜지보다 91 mm 높아 말에 닿지 않으므로 넣지 않는다.

좌표 규약
    yaw 는 /pos_cmd 의 yaw (TOP_DOWN roll π, pitch 0). 손가락이 벌어지는 축은 플랜지 y 축이고
    월드에서 (sin yaw, -cos yaw) 방향 — 즉 손가락 축 각도 φ = yaw - 90°.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from functools import lru_cache

import numpy as np

import kinematics as K

# ── 형상 (mm) ────────────────────────────────────────────────────────────
FINGERTIP = 135.8          # 플랜지 → 손가락 끝
BOARD_Z = 0.0              # 보드면의 로봇 z (보드면 높이에서 집을 때 손가락 끝 4.3 mm — 2026-10-20 가정)
PIECE_H = 48.0
PIECE_D = 22.0

# 손가락 (link7, 닫힌 상태, 안쪽 면이 y=0 인 쪽) — 플랜지 기준 (z0, z1, x0, x1, y0, y1).
# z 는 플랜지에서 아래로 (도구 방향). 끝 15 mm 단면 24~27 x 7.5~8.5 mm, 위로 갈수록 넓어진다.
FINGER_SLABS = (
    (59.3, 66.0, -10.6, 28.0, -26.5, -2.0),
    (66.0, 72.0, -28.0, 28.0, -26.5, -2.0),
    (72.0, 78.0, -26.2, 26.2, -25.0, -2.0),
    (78.0, 84.0, -23.4, 23.4, -22.3, -2.0),
    (84.0, 90.0, -21.1, 21.1, -19.7, -2.0),
    (90.0, 100.0, -19.2, 19.2, -17.4, -2.0),
    (100.0, 110.0, -16.8, 16.8, -13.8, -1.4),
    (110.0, 120.0, -15.2, 15.2, -10.9, -0.5),
    (120.0, 128.0, -13.7, 13.7, -8.7, 0.0),
    (128.0, 135.8, -12.2, 12.2, -7.5, 0.0),
)
# 그리퍼 몸체 (link6 + gripper_base). 손가락 레일이 y ±72.5 mm 로 넓다.
BASE_SLABS = (
    (-4.0, 40.0, -28.5, 28.5, -28.5, 28.5),
    (40.0, 56.0, -40.0, 30.5, -72.5, 72.5),
    (56.0, 63.0, -12.9, 12.9, -72.5, 72.5),
)

SAMPLE_MM = 4.0            # 표면 점 간격
CLEAR_MM = 5.0             # 이보다 가까우면 충돌로 본다 (교정 교차검증 오차 평균 3.7 mm 를 덮는다)

# ── 높이 (플랜지 mm) ─────────────────────────────────────────────────────
APPROACH_EMPTY = 190.0
APPROACH_HOLD = 190.0
AFTER_PLACE = 195.0
VIA_TOP = 237.0            # 들어 올려도 막힐 때 마지막으로 시도하는 높이 (이동 높이 237.6 이 상한)
SIDE_MM = 60.0             # 옆으로 비킨 경유점 거리

# ── 기준 ─────────────────────────────────────────────────────────────────
YAW_STEP_DEG = 15.0
TILT_MAX_DEG = 20.0        # 들고 있을 때 그리퍼 기울기 상한
MARGIN_OK_DEG = 20.0       # 관절 한계 여유가 이 이상이면 같은 것으로 본다
CLEAR_PREF_MM = 10.0       # 충돌 여유가 이보다 작으면 모자란 만큼 불리하게 본다 (최소는 CLEAR_MM)
JOINT_W = np.array([3.0, 3.0, 2.0, 1.0, 1.0, 0.5])   # 큰 관절일수록 비싸다
PATH_STEP_DEG = 1.0
GRIP_OPEN_MM = 55.0        # place_calib.GRIP_OPEN
GRIP_RELEASE_MM = 32.0     # place_calib.GRIP_RELEASE
HELD_W_MM = 22.0           # 물고 있을 때 손가락 사이 (말 지름)


def _box_surface(x0, x1, y0, y1, z0, z1, step=SAMPLE_MM) -> np.ndarray:
    xs = np.linspace(x0, x1, max(2, math.ceil((x1 - x0) / step) + 1))
    ys = np.linspace(y0, y1, max(2, math.ceil((y1 - y0) / step) + 1))
    zs = np.linspace(z0, z1, max(2, math.ceil((z1 - z0) / step) + 1))
    faces = []
    for a, b, fixed, axis in ((xs, ys, (z0, z1), 2), (xs, zs, (y0, y1), 1), (ys, zs, (x0, x1), 0)):
        A, B = np.meshgrid(a, b, indexing="ij")
        for f in fixed:
            P = np.empty((A.size, 3))
            others = [i for i in range(3) if i != axis]
            P[:, others[0]], P[:, others[1]], P[:, axis] = A.ravel(), B.ravel(), f
            faces.append(P)
    return np.unique(np.round(np.vstack(faces), 3), axis=0)


def _cylinder_surface(r, z0, z1, step=SAMPLE_MM) -> np.ndarray:
    n = max(8, math.ceil(2 * math.pi * r / step))
    a = np.linspace(0, 2 * math.pi, n, endpoint=False)
    zs = np.linspace(z0, z1, max(2, math.ceil((z1 - z0) / step) + 1))
    side = np.array([(r * math.cos(t), r * math.sin(t), z) for z in zs for t in a])
    caps = [np.array([(rr * math.cos(t), rr * math.sin(t), z)
                      for rr in np.arange(0, r + 1e-9, step) for t in a]) for z in (z0, z1)]
    return np.vstack([side] + caps)


_BASE = np.vstack([_box_surface(x0, x1, y0, y1, z0, z1) for z0, z1, x0, x1, y0, y1 in BASE_SLABS])
_FINGER = np.vstack([_box_surface(x0, x1, y0, y1, z0, z1) for z0, z1, x0, x1, y0, y1 in FINGER_SLABS])


@lru_cache(maxsize=32)
def gripper_points(width_mm: float, held_g: float | None = None) -> np.ndarray:
    """플랜지 좌표의 그리퍼 표면 점. width = 손가락 안쪽 면 사이 (드라이버 그리퍼 값).
    held_g: 물고 있으면 말 꼭대기에서 손가락 끝까지 깊이 g (mm) — 말을 원기둥으로 붙인다."""
    f1 = _FINGER.copy()
    f1[:, 1] -= width_mm / 2.0
    f2 = _FINGER.copy()
    f2[:, 1] = -f2[:, 1] + width_mm / 2.0
    parts = [_BASE, f1, f2]
    if held_g is not None:
        top = FINGERTIP - held_g                      # 플랜지 z 는 아래로 → 말은 top~top+H
        parts.append(_cylinder_surface(PIECE_D / 2, top, top + PIECE_H))
    return np.vstack(parts)


def tool_T(x, y, z, yaw) -> np.ndarray:
    return K.pose(x, y, z, math.pi, 0.0, yaw)


def to_world(T: np.ndarray, pts: np.ndarray) -> np.ndarray:
    return pts @ T[:3, :3].T + T[:3, 3]


def tilt_deg(T: np.ndarray) -> float:
    """도구 축(플랜지 z)이 수직 아래에서 기운 각도."""
    return math.degrees(math.acos(max(-1.0, min(1.0, -T[2, 2]))))


def clearance(world: np.ndarray, pieces_xy: np.ndarray, board: bool = True) -> tuple[float, str]:
    """점들과 장애물(말 원기둥, 보드면) 사이의 최소 거리 (mm) 와 그 대상."""
    best, what = math.inf, ""
    if board:
        d = float(world[:, 2].min() - BOARD_Z)
        if d < best:
            best, what = d, "보드면"
    if len(pieces_xy):
        low = world[world[:, 2] < BOARD_Z + PIECE_H + CLEAR_MM + 50.0]
        if len(low):
            r = PIECE_D / 2
            dxy = np.linalg.norm(low[:, None, :2] - pieces_xy[None, :, :], axis=2) - r
            dz = (low[:, 2] - (BOARD_Z + PIECE_H))[:, None]
            outside = np.sqrt(np.maximum(dxy, 0) ** 2 + np.maximum(dz, 0) ** 2)
            inside = np.minimum(np.maximum(dxy, dz), 0)
            dist = np.where((dxy > 0) | (dz > 0), outside, inside)
            j = int(np.argmin(dist.min(axis=0)))
            d = float(dist[:, j].min())
            if d < best:
                best, what = d, f"말 #{j}"
    return best, what


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def ik_top_down(x, y, z, yaw, seed=None):
    """아래를 향한 자세의 IK. seed 가 없으면 '편한 자세' 근처에서 시작한다."""
    if seed is None:
        az = math.atan2(y, x)
        # 아래를 향한 자세에서 관절 6 = 편한 yaw - yaw (실기 확인: (280,-80) yaw 90° → 관절 6 +74°)
        seed = [az, 1.5, -1.0, 0.0, 1.0, wrap(K.comfortable_yaw(x, y) - yaw)]
    return K.ik(tool_T(x, y, z, yaw), seed)


# ── 계획 결과 ───────────────────────────────────────────────────────────

@dataclass
class Waypoint:
    """실행 단위. kind: free (한 번에 보내기, 관절 보간) | vertical (수직 스트리밍) |
    descend (접촉 감지 하강) | zero (관절 영점)."""
    kind: str
    xyz: tuple[float, float, float]
    yaw: float
    width: float
    q: np.ndarray | None = None

    def to_dict(self) -> dict:
        return {"kind": self.kind, "xyz_mm": [round(v, 1) for v in self.xyz],
                "yaw_deg": round(math.degrees(self.yaw), 1), "width_mm": self.width,
                "q_deg": None if self.q is None else [round(v, 1) for v in np.degrees(self.q)]}


@dataclass
class Plan:
    kind: str                          # pick | place
    ok: bool
    reason: str = ""
    yaw: float | None = None           # 접근 yaw
    approach_z: float | None = None    # 근접 구간 경계 (플랜지 mm)
    low_z: float | None = None         # 집는/놓는 높이
    after_z: float | None = None       # 끝나고 머무를 높이
    waypoints: list[Waypoint] = field(default_factory=list)
    min_clear_mm: float | None = None
    max_tilt_deg: float | None = None
    joint_travel_deg: float | None = None
    limit_margin_deg: float | None = None
    route: str = ""                    # direct | raised | side
    candidates: int = 0

    def to_dict(self) -> dict:
        r = lambda v, n=1: None if v is None else round(v, n)
        return {"kind": self.kind, "ok": self.ok, "reason": self.reason,
                "yaw_deg": r(None if self.yaw is None else math.degrees(self.yaw)),
                "approach_z": r(self.approach_z), "low_z": r(self.low_z), "after_z": r(self.after_z),
                "route": self.route, "min_clear_mm": r(self.min_clear_mm),
                "max_tilt_deg": r(self.max_tilt_deg), "joint_travel_deg": r(self.joint_travel_deg),
                "limit_margin_deg": r(self.limit_margin_deg), "candidates": self.candidates,
                "waypoints": [w.to_dict() for w in self.waypoints]}


@dataclass
class _Cand:
    yaw: float
    q_high: np.ndarray
    q_low: np.ndarray
    margin: float
    travel: float
    clear: float

    def cost(self) -> tuple:
        # 한계 여유 → 이웃과의 여유 → 이동량. 여유가 빠듯한(5~10 mm) 방향보다 조금 더 돌더라도
        # 넉넉한 방향을 고른다 (2026-10-22: 이웃 방향과 54° 어긋난 축으로 여유 6 mm 를 골랐다).
        return (round(max(0.0, MARGIN_OK_DEG - self.margin)),
                round(max(0.0, CLEAR_PREF_MM - self.clear)), self.travel)


class Planner:
    """pieces_xy: 장애물 말 중심 (로봇 mm). 집을 말·들고 있는 말은 넣지 않는다.
    grasp_z: 집는/놓는 플랜지 높이 (mm). g: 말 꼭대기에서 손가락 끝까지 (mm)."""

    def __init__(self, pieces_xy, grasp_z: float, g: float, tilt_max: float = TILT_MAX_DEG) -> None:
        self.pieces = np.asarray(pieces_xy, float).reshape(-1, 2)
        self.grasp_z = float(grasp_z)
        self.g = float(g)
        self.tilt_max = tilt_max

    # 근접 구간 ------------------------------------------------------------
    def _via_heights(self, held: bool) -> tuple[float, float]:
        """막혔을 때 들어 올려 지나갈 플랜지 높이: 말 위를 CLEAR_MM 띄우고 넘는 최소 높이, 그다음 상한.
        낮을수록 관절 5 가 한계에서 멀다 (2026-11-03: 고정값 225 는 보드면 0.3 mm 변화로 여유 4.6 mm 가 되어
        237 mm 로 올라갔다, r 330 에서 관절 5 여유 0.3°)."""
        tip_or_bottom = self.grasp_z if held else FINGERTIP + BOARD_Z
        return float(math.ceil(tip_or_bottom + PIECE_H + CLEAR_MM)), VIA_TOP

    def _vertical_clear(self, xy, z_from, z_to, yaw, width, held, pieces, board=True) -> tuple[float, str]:
        pts = gripper_points(width, self.g if held else None)
        worst, what = math.inf, ""
        for z in np.arange(min(z_from, z_to), max(z_from, z_to) + 1e-9, 3.0):
            d, w = clearance(to_world(tool_T(xy[0], xy[1], z, yaw), pts), pieces, board)
            if d < worst:
                worst, what = d, w
        return worst, what

    def _candidates(self, xy, z_high, z_low, width, held, q_start, pieces, board=True) -> list[_Cand]:
        out = []
        seen = set()
        for k in range(int(round(180 / YAW_STEP_DEG))):
            phi = math.radians(k * YAW_STEP_DEG)
            for yaw in (wrap(phi + math.pi / 2), wrap(phi - math.pi / 2)):
                key = round(math.degrees(yaw), 3)
                if key in seen:
                    continue
                seen.add(key)
                q_high, ok1 = ik_top_down(xy[0], xy[1], z_high, yaw)
                if not ok1:
                    continue
                q_low, ok2 = K.ik(tool_T(xy[0], xy[1], z_low, yaw), q_high)
                if not ok2:
                    continue
                clear, _ = self._vertical_clear(xy, z_high, z_low, yaw, width, held, pieces, board)
                if clear < CLEAR_MM:
                    continue
                margin = float(min(K.limit_margin_deg(q_high).min(), K.limit_margin_deg(q_low).min()))
                travel = float(np.sum(JOINT_W * np.abs(np.degrees(q_high - q_start))))
                out.append(_Cand(yaw, q_high, q_low, margin, travel, clear))
        out.sort(key=_Cand.cost)
        return out

    # 자유 구간 ------------------------------------------------------------
    def _free_clear(self, qa, qb, width, held) -> tuple[float, float, str]:
        """관절 보간 qa→qb 의 최소 여유 (mm), 최대 기울기 (deg), 걸린 것."""
        pts = gripper_points(width, self.g if held else None)
        n = max(2, int(math.ceil(float(np.max(np.abs(np.degrees(qb - qa)))) / PATH_STEP_DEG)) + 1)
        worst, tilt, what = math.inf, 0.0, ""
        for s in np.linspace(0.0, 1.0, n):
            T = K.fk(qa + (qb - qa) * s)
            d, w = clearance(to_world(T, pts), self.pieces)
            if d < worst:
                worst, what = d, w
            if held:
                tilt = max(tilt, tilt_deg(T))
        return worst, tilt, what

    def _ok(self, clear, tilt, held) -> bool:
        return clear >= CLEAR_MM and (not held or self.tilt_max is None or tilt <= self.tilt_max)

    def _route(self, q_start, xyz_start, yaw_start, cand, xy_end, z_end, width, held):
        """q_start → (xy_end, z_end, cand.yaw). (경로점들, 최소 여유, 최대 기울기, 이름) 또는 None."""
        clear, tilt, _ = self._free_clear(q_start, cand.q_high, width, held)
        if self._ok(clear, tilt, held):
            return [Waypoint("free", (*xy_end, z_end), cand.yaw, width, cand.q_high)], clear, tilt, "direct"
        if xyz_start is None:
            return None
        sx, sy, sz = xyz_start
        for zv in self._via_heights(held):
            zv = max(zv, sz, z_end)
            qa, oka = K.ik(tool_T(sx, sy, zv, yaw_start), q_start)
            qb, okb = K.ik(tool_T(xy_end[0], xy_end[1], zv, cand.yaw), cand.q_high)
            if not (oka and okb):
                continue
            up = self._vertical_clear((sx, sy), sz, zv, yaw_start, width, held, self.pieces)[0]
            down = self._vertical_clear(xy_end, zv, z_end, cand.yaw, width, held, self.pieces)[0]
            c, t, _ = self._free_clear(qa, qb, width, held)
            if self._ok(min(c, up, down), t, held):
                wps = [Waypoint("vertical", (sx, sy, zv), yaw_start, width, qa),
                       Waypoint("free", (xy_end[0], xy_end[1], zv), cand.yaw, width, qb),
                       Waypoint("vertical", (*xy_end, z_end), cand.yaw, width, cand.q_high)]
                return wps, min(c, up, down), t, "raised"
            # 옆으로 비킨 경유점
            mid = (np.array([sx, sy]) + np.array(xy_end)) / 2
            d = np.array(xy_end) - np.array([sx, sy])
            if np.linalg.norm(d) < 1e-6:
                continue
            nrm = np.array([-d[1], d[0]]) / np.linalg.norm(d)
            for side in (1, -1):
                m = mid + side * SIDE_MM * nrm
                ym = wrap((yaw_start + cand.yaw) / 2)
                qm, okm = K.ik(tool_T(m[0], m[1], zv, ym), (qa + qb) / 2)
                if not okm:
                    continue
                c1, t1, _ = self._free_clear(qa, qm, width, held)
                c2, t2, _ = self._free_clear(qm, qb, width, held)
                cc, tt = min(c1, c2, up, down), max(t1, t2)
                if self._ok(cc, tt, held):
                    wps = [Waypoint("vertical", (sx, sy, zv), yaw_start, width, qa),
                           Waypoint("free", (m[0], m[1], zv), ym, width, qm),
                           Waypoint("free", (xy_end[0], xy_end[1], zv), cand.yaw, width, qb),
                           Waypoint("vertical", (*xy_end, z_end), cand.yaw, width, cand.q_high)]
                    return wps, cc, tt, "side"
        return None

    def _best(self, kind, cands, q_start, xyz_start, yaw_start, xy, z_high, width, held):
        if not cands:
            return None
        for cand in cands:
            r = self._route(q_start, xyz_start, yaw_start, cand, xy, z_high, width, held)
            if r is not None:
                return cand, r
        return None

    # 공개 ------------------------------------------------------------------
    def plan_pick(self, src_xy, q_start, xyz_start=None, yaw_start=None) -> Plan:
        """빈 그리퍼로 src 위 근접 경계까지 → 수직 하강 → (닫기) → 수직 상승 후 대기."""
        src = np.asarray(src_xy, float)
        q_start = np.asarray(q_start, float)
        z_app = APPROACH_EMPTY
        z_hold = APPROACH_HOLD
        # 하강은 벌린 손가락으로 (집을 말도 장애물로 넣어 손가락이 치지 않는지 본다)
        pieces_with_src = np.vstack([self.pieces, src[None]]) if len(self.pieces) else src[None]
        cands = self._candidates(src, z_app, self.grasp_z, GRIP_OPEN_MM, False, q_start, pieces_with_src)
        plan = Plan("pick", False, approach_z=z_app, low_z=self.grasp_z, after_z=z_hold,
                    candidates=len(cands))
        if not cands:
            plan.reason = "접근할 수 있는 방향이 없다 (주변이 막혔거나 한계 밖)"
            return plan
        # 들어 올릴 때는 물고 있는 말이 이웃에 걸리지 않아야 한다
        cands = [c for c in cands
                 if self._vertical_clear(src, self.grasp_z, z_hold, c.yaw, HELD_W_MM, True,
                                         self.pieces, board=False)[0] >= CLEAR_MM]
        if not cands:
            plan.reason = "집은 뒤 들어 올릴 때 이웃 말에 걸린다"
            return plan
        best = self._best("pick", cands, q_start, xyz_start, yaw_start, src, z_app, GRIP_OPEN_MM, False)
        if best is None:
            plan.reason = "출발 자세에서 접근 위치로 가는 길이 막혔다"
            return plan
        cand, (wps, clear, tilt, route) = best
        q_hold, _ = K.ik(tool_T(src[0], src[1], z_hold, cand.yaw), cand.q_low)
        wps = wps + [Waypoint("descend", (src[0], src[1], self.grasp_z), cand.yaw, GRIP_OPEN_MM, cand.q_low),
                     Waypoint("vertical", (src[0], src[1], z_hold), cand.yaw, HELD_W_MM, q_hold)]
        return self._finish(plan, cand, wps, clear, tilt, route, q_start)

    def plan_place(self, dst_xy, q_start, xyz_start, yaw_start) -> Plan:
        """들고 dst 위 근접 경계까지 → 수직 하강(놓기) → (벌리기) → 195 mm 로 상승 → 영점."""
        dst = np.asarray(dst_xy, float)
        q_start = np.asarray(q_start, float)
        z_app = APPROACH_HOLD
        # 하강: 물고 있는 말은 끝에 보드에 닿는다 → 보드면은 보지 않고 이웃만 본다
        cands = self._candidates(dst, z_app, self.grasp_z, HELD_W_MM, True, q_start, self.pieces,
                                 board=False)
        plan = Plan("place", False, approach_z=z_app, low_z=self.grasp_z, after_z=AFTER_PLACE,
                    candidates=len(cands))
        if not cands:
            plan.reason = "내려놓을 수 있는 방향이 없다 (이웃이 너무 가깝거나 한계 밖)"
            return plan
        # 벌린 뒤 올라올 때: 방금 놓은 말 + 이웃
        placed = np.vstack([self.pieces, dst[None]]) if len(self.pieces) else dst[None]
        cands = [c for c in cands
                 if self._vertical_clear(dst, self.grasp_z, AFTER_PLACE, c.yaw, GRIP_RELEASE_MM,
                                         False, placed)[0] >= CLEAR_MM]
        if not cands:
            plan.reason = "놓은 뒤 올라올 때 손가락이 말에 걸린다"
            return plan
        best = self._best("place", cands, q_start, xyz_start, yaw_start, dst, z_app, HELD_W_MM, True)
        if best is None:
            plan.reason = "들고 가는 길이 막혔다 (경유 자세로도 안 됨)"
            return plan
        cand, (wps, clear, tilt, route) = best
        q_after, _ = K.ik(tool_T(dst[0], dst[1], AFTER_PLACE, cand.yaw), cand.q_low)
        # 영점으로 물러나는 길 (빈 그리퍼, 놓은 말 포함)
        back = Planner(placed, self.grasp_z, self.g)
        c_back, _, what = back._free_clear(q_after, np.zeros(6), GRIP_RELEASE_MM, False)
        if c_back < CLEAR_MM:
            plan.reason = f"놓은 뒤 영점으로 물러나는 길이 막혔다 ({what}, {c_back:.1f} mm)"
            return plan
        wps = wps + [Waypoint("descend", (dst[0], dst[1], self.grasp_z), cand.yaw, HELD_W_MM, cand.q_low),
                     Waypoint("vertical", (dst[0], dst[1], AFTER_PLACE), cand.yaw, GRIP_RELEASE_MM, q_after),
                     Waypoint("zero", tuple(K.fk(np.zeros(6))[:3, 3]), 0.0, GRIP_RELEASE_MM, np.zeros(6))]
        return self._finish(plan, cand, wps, min(clear, c_back), tilt, route, q_start)

    def _finish(self, plan, cand, wps, clear, tilt, route, q_start) -> Plan:
        plan.ok = True
        plan.yaw = cand.yaw
        plan.waypoints = wps
        plan.min_clear_mm = min(clear, cand.clear)
        plan.max_tilt_deg = tilt
        qs = [q_start] + [w.q for w in wps if w.q is not None]
        plan.joint_travel_deg = float(sum(np.max(np.abs(np.degrees(b - a))) for a, b in zip(qs, qs[1:])))
        plan.limit_margin_deg = cand.margin
        plan.route = route
        return plan


def main() -> int:
    """스냅샷으로 계획만 해 본다 (로봇 없음).
        python tools/planner.py results/workspace/<id>.json [--allow-stale]"""
    import argparse
    import json
    import pathlib
    from robot_exec import BoardToRobot
    from workspace import Snapshot, OUT_DIR
    ap = argparse.ArgumentParser()
    ap.add_argument("path", nargs="?")
    ap.add_argument("--allow-stale", action="store_true")
    ap.add_argument("--grasp-z", type=float, default=171.8)
    ap.add_argument("--g", type=float, default=12.0)
    args = ap.parse_args()
    path = pathlib.Path(args.path) if args.path else max(OUT_DIR.glob("*.json"), key=lambda p: p.stat().st_mtime)
    snap = Snapshot.load(path)
    tf = BoardToRobot.load(allow_stale=args.allow_stale)
    if snap.held is None and snap.source_mm is not None:
        snap.mark_picked()
    obstacles = [tf.robot_mm(p.board_mm) for p in snap.pieces]
    pl = Planner(obstacles, args.grasp_z, args.g)
    src = tf.robot_mm(snap.source_mm)
    pick = pl.plan_pick(src, np.zeros(6), tuple(K.fk(np.zeros(6))[:3, 3]), 0.0)
    print("pick ", json.dumps({k: v for k, v in pick.to_dict().items() if k != "waypoints"}, ensure_ascii=False))
    if pick.ok and snap.destination_mm is not None:
        last = pick.waypoints[-1]
        place = pl.plan_place(tf.robot_mm(snap.destination_mm), last.q, last.xyz, last.yaw)
        print("place", json.dumps({k: v for k, v in place.to_dict().items() if k != "waypoints"}, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    import pathlib as _p
    import sys as _s
    _s.path.insert(0, str(_p.Path(__file__).resolve().parent))
    _s.path.insert(0, str(_p.Path(__file__).resolve().parent.parent))
    raise SystemExit(main())
