#!/usr/bin/env python3
"""우리 기구학(tools/kinematics.py)이 실제 팔과 맞는지 잰다. 빈 그리퍼로만 움직인다.

자세마다:
    /pos_cmd 로 보낸다 → 멈추면 /joint_states_single(실제 관절)과 /end_pose 를 읽는다.
    ① FK(실제 관절) 와 /end_pose 의 차이       → 우리 FK 가 펌웨어와 같은가
    ② IK(목표, 실제 관절 근처 seed) 와 실제 관절 → 우리 IK 가 펌웨어와 같은 해를 내는가
    ③ IK(목표, 영점 seed) 와 실제 관절           → seed 없이도 같은 해인가

높이는 205 mm (손가락 끝이 보드 위 약 69 mm) — 48 mm 말 위를 지나므로 말이 있어도 된다.
yaw 는 지금 쓰는 90° 와, 관절 6 이 0° 근처가 되는 "편한 yaw" 를 번갈아 본다.

    python tools/probe_ik.py              # 기본 자세 10개
    python tools/probe_ik.py --dry        # 목표와 예상 관절만 출력, 움직이지 않음
결과: results/ik_probe_YYYYmmdd_HHMMSS.jsonl
"""
from __future__ import annotations

import argparse
import json
import math
import pathlib
import sys
import time

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))

import kinematics as K  # noqa: E402

Z = 205.0
SPOTS = [(250.0, 0.0), (320.0, 0.0), (250.0, 80.0), (250.0, -80.0), (300.0, 50.0)]
GRIP_OPEN = 0.055


def targets():
    for x, y in SPOTS:
        for label, yaw in (("yaw90", math.pi / 2), ("편한yaw", K.comfortable_yaw(x, y))):
            yield x, y, Z, yaw, label


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry", action="store_true")
    ap.add_argument("--settle", type=float, default=1.0, help="멈춘 뒤 읽기까지 기다리는 초")
    args = ap.parse_args()

    if args.dry:
        for x, y, z, yaw, label in targets():
            q, ok = K.ik(K.pose(x, y, z, yaw=yaw), np.zeros(6))
            print(f"({x:.0f},{y:.0f},{z:.0f}) {label:6s} yaw {math.degrees(yaw):6.1f}°  "
                  f"예상 관절 {np.round(np.degrees(q)).astype(int)}  ok={ok}")
        return 0

    from sensor_msgs.msg import JointState
    from board_robot_calib import Robot, StopRequested
    from place_calib import go_zero, wait_pose

    robot = Robot()
    if wait_pose(robot) is None:
        print("/end_pose 없음 — 드라이버·enable 확인", file=sys.stderr)
        return 1
    joints = {}
    robot.node.create_subscription(
        JointState, "joint_states_single",
        lambda m: joints.__setitem__("q", np.array(m.position[:6], float)), 5)
    out = ROOT / f"results/ik_probe_{time.strftime('%Y%m%d_%H%M%S')}.jsonl"
    print(f"기록: {out}")
    rows = []
    try:
        for x, y, z, yaw, label in targets():
            got = robot.move(x / 1000.0, y / 1000.0, z / 1000.0, yaw, gripper=GRIP_OPEN)
            robot.spin(args.settle)
            q_meas = joints.get("q")
            p = robot.pose
            if q_meas is None or p is None:
                print("  관절/자세 피드백 없음 — 건너뜀", file=sys.stderr)
                continue
            end_mm = np.array([p.position.x, p.position.y, p.position.z]) * 1000.0
            target = K.pose(x, y, z, yaw=yaw)
            fk_err = float(np.linalg.norm(K.fk(q_meas)[:3, 3] - end_mm))
            q_near, ok_near = K.ik(target, q_meas)
            q_zero, ok_zero = K.ik(target, np.zeros(6))
            d_near = float(np.degrees(np.abs(q_near - q_meas)).max())
            d_zero = float(np.degrees(np.abs(q_zero - q_meas)).max())
            reach = float(np.linalg.norm(end_mm - [x, y, z]))
            row = {"target_mm": [x, y, z], "yaw_deg": round(math.degrees(yaw), 2), "label": label,
                   "end_pose_mm": end_mm.round(2).tolist(),
                   "q_meas_deg": np.degrees(q_meas).round(2).tolist(),
                   "fk_err_mm": round(fk_err, 2), "reach_err_mm": round(reach, 2),
                   "ik_near_maxdiff_deg": round(d_near, 2), "ik_zero_maxdiff_deg": round(d_zero, 2),
                   "ik_ok": [ok_near, ok_zero]}
            rows.append(row)
            with out.open("a") as f:
                f.write(json.dumps(row, ensure_ascii=False) + "\n")
            print(f"({x:.0f},{y:.0f}) {label:6s} 관절 {np.round(np.degrees(q_meas)).astype(int)}  "
                  f"FK오차 {fk_err:.2f} mm  IK차(근처/영점) {d_near:.2f}°/{d_zero:.2f}°  "
                  f"목표까지 {reach:.1f} mm")
    except (KeyboardInterrupt, StopRequested):
        robot.hold_here()
        print("\n중단 — 그 자리에 세웠다.", file=sys.stderr)
    finally:
        print("초기 자세로 돌아간다.")
        go_zero(robot, GRIP_OPEN)
        robot.close()
    if rows:
        fk = max(r["fk_err_mm"] for r in rows)
        dn = max(r["ik_near_maxdiff_deg"] for r in rows)
        dz = max(r["ik_zero_maxdiff_deg"] for r in rows)
        print(f"\n요약 {len(rows)}개: FK 오차 최대 {fk:.2f} mm, IK 관절 차 최대 (근처 seed) {dn:.2f}° / "
              f"(영점 seed) {dz:.2f}°")
        print("판정: FK < 1 mm, IK 차 < 1° 이면 우리 기구학으로 계획해도 펌웨어와 같은 자세가 된다.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
