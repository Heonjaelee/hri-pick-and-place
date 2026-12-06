"""Piper 기구학 (tools/kinematics.py) 시험."""
from __future__ import annotations

import math
import pathlib
import sys

import numpy as np
import pytest

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))

import kinematics as K  # noqa: E402

# 2026-10-01 실험 위치 (플랜지 mm)
SPOTS = [(247.1, -22.3, 172.1), (319.0, -21.8, 172.1), (254.2, 77.9, 172.1), (250.0, 0.0, 205.0)]


def test_fk_zero_matches_end_pose():
    """영점 자세의 /end_pose 실측값 (56.1, 0, 213.3) mm."""
    assert K.fk(np.zeros(6))[:3, 3] == pytest.approx([56.1, 0.0, 213.3], abs=0.1)


@pytest.mark.parametrize("x,y,z", SPOTS)
def test_ik_roundtrip(x, y, z):
    target = K.pose(x, y, z, yaw=K.comfortable_yaw(x, y))
    q, ok = K.ik(target, np.zeros(6))
    assert ok
    err = K.pose_error(K.fk(q), target)
    assert np.linalg.norm(err[:3]) < 0.1
    assert np.all(q >= K.Q_MIN - 1e-9) and np.all(q <= K.Q_MAX + 1e-9)


@pytest.mark.parametrize("x,y,z", SPOTS)
def test_comfortable_yaw_puts_joint6_near_zero(x, y, z):
    q, ok = K.ik(K.pose(x, y, z, yaw=K.comfortable_yaw(x, y)), np.zeros(6))
    assert ok
    assert abs(math.degrees(q[5])) < 2.0


def test_current_fixed_yaw_is_near_joint6_limit():
    """지금 고정값 yaw 90° 는 g2 에서 관절 6 이 107° (한계 120°)."""
    q, ok = K.ik(K.pose(254.2, 77.9, 172.1, yaw=math.pi / 2), np.radians([0, 90, -50, 0, 50, 90]))
    assert ok
    assert math.degrees(q[5]) == pytest.approx(107.0, abs=1.5)


def test_travel_height_238_puts_joint5_at_limit():
    """이동 높이 238mm 에서 관절 5 가 한계(70°) 1° 앞까지 간다 → 도달 한계의 정체."""
    q, ok = K.ik(K.pose(320.0, 0.0, 238.0, yaw=math.pi), np.zeros(6))
    assert ok
    assert K.limit_margin_deg(q)[4] < 2.0
    q2, ok2 = K.ik(K.pose(320.0, 0.0, 190.0, yaw=math.pi), np.zeros(6))
    assert ok2 and K.limit_margin_deg(q2)[4] > 10.0


def test_seed_selects_nearby_solution():
    """seed 를 주면 그 근처 해 — 관절을 덜 움직이는 해를 고를 수 있다."""
    target = K.pose(250.0, 0.0, 205.0, yaw=math.pi)
    seed = np.radians([0, 85, -50, 0, 60, 0])
    q, ok = K.ik(target, seed)
    assert ok
    assert np.degrees(np.abs(q - seed)).max() < 10.0
