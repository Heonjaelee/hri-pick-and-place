#!/usr/bin/env python3
"""한 번 보낸 /pos_cmd 의 실제 경로가 관절 공간 직선 보간과 얼마나 다른지 잰다. 빈 그리퍼로만.

경로 계획기(tools/planner.py)는 자유 구간을 관절 보간으로 보고 충돌 검사를 한다.
펌웨어가 정말 그렇게 움직이는지 (관절들이 동시에 출발·도착하는지) 확인하는 도구.

이동마다:
    /joint_states_single 를 기록 → 각 시점의 관절 q 를 출발→도착 관절 직선에 투영(진행률 s)
    → FK(q) 와 FK(직선 위 s) 의 플랜지 거리 = 관절 보간에서 벗어난 정도
    → 손가락 끝 최저 높이 (실제 / 관절 보간 예측)
마지막에 같은 자리에서 yaw 만 돌려 move() 가 회전을 기다리는지 본다.

    python tools/path_probe.py --dry      # 이동 목록과 예측만
    python tools/path_probe.py
결과: results/path_probe_YYYYmmdd_HHMMSS.jsonl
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
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

import kinematics as K  # noqa: E402
from planner import FINGERTIP, ik_top_down  # noqa: E402

GRIP = 0.032
Y90 = math.pi / 2


def cy(x, y):
    return K.comfortable_yaw(x, y)


# (이름, x, y, z mm, yaw rad). 플랜지 205 mm 이상. 말이 있는 (280, 0) 바로 위는 지나지 않는다.
MOVES = [
    ("영점→좌", 250.0, -80.0, 225.0, cy(250, -80)),
    ("좌→우 (j1 큼)", 250.0, 80.0, 225.0, cy(250, 80)),
    ("우→앞 + yaw 90", 330.0, -50.0, 225.0, Y90),
    ("앞→뒤 + yaw 편함", 220.0, -50.0, 225.0, cy(220, -50)),
    ("뒤→좌 낮게 (205)", 280.0, -80.0, 205.0, cy(280, -80)),
]
YAW_ONLY = [(280.0, -80.0, 205.0, Y90), (280.0, -80.0, 205.0, cy(280, -80))]


def predict(qa, qb, n=200):
    zs = []
    for s in np.linspace(0, 1, n):
        zs.append(K.fk(qa + (qb - qa) * s)[2, 3] - FINGERTIP)
    return float(min(zs))


def analyse(samples, qa, qb):
    """samples: [(t, q)]. 관절 보간에서 벗어난 거리(플랜지 mm) 최대, 실제 손가락 끝 최저 높이."""
    d = qb - qa
    nn = float(d @ d)
    dev, tip_min, s_list = [], math.inf, []
    for _, q in samples:
        s = 0.0 if nn < 1e-12 else float(np.clip((q - qa) @ d / nn, 0, 1))
        p_act = K.fk(q)[:3, 3]
        p_lin = K.fk(qa + d * s)[:3, 3]
        dev.append(float(np.linalg.norm(p_act - p_lin)))
        tip_min = min(tip_min, float(p_act[2] - FINGERTIP))
        s_list.append(s)
    # 관절별 진행률이 얼마나 어긋나는가 (동시 출발·도착이면 0)
    prog = []
    for _, q in samples:
        with np.errstate(divide="ignore", invalid="ignore"):
            r = np.where(np.abs(d) > 1e-3, (q - qa) / d, np.nan)
        if np.sum(~np.isnan(r)) >= 2:
            prog.append(float(np.nanmax(r) - np.nanmin(r)))
    return (max(dev) if dev else None, tip_min, max(prog) if prog else 0.0)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry", action="store_true")
    ap.add_argument("--stream", action="store_true",
                    help="/pos_cmd 한 번 보내기 대신 관절 직선을 /joint_ctrl_single 로 스트리밍 (Robot.stream_joints)")
    ap.add_argument("--joint-speed", type=float, default=30.0, help="스트리밍 때 가장 많이 도는 관절 속도 °/s")
    args = ap.parse_args()

    q = np.zeros(6)
    print("이동 목록 (손가락 끝 높이 = 플랜지 - 135.8 mm, 말 꼭대기 48 mm):")
    plan = []
    for name, x, y, z, yaw in MOVES:
        qb, ok = ik_top_down(x, y, z, yaw)
        if not ok:
            print(f"  {name}: IK 실패", file=sys.stderr)
            return 1
        lo = predict(q, qb)
        print(f"  {name:18s} → ({x:.0f}, {y:.0f}, {z:.0f}) yaw {math.degrees(yaw):6.1f}°  "
              f"관절 {np.degrees(qb).round(0)}  관절보간 예측 손가락 끝 최저 {lo:.0f} mm")
        plan.append((name, x, y, z, yaw, q, qb, lo))
        q = qb
    print(f"  yaw 만 회전 @ (280,-80,205): {', '.join(f'{math.degrees(y):.0f}°' for *_, y in YAW_ONLY)}  → 영점")
    if args.dry:
        return 0

    from sensor_msgs.msg import JointState
    from board_robot_calib import Robot
    from place_calib import go_zero, wait_pose
    robot = Robot()
    if wait_pose(robot) is None:
        print("/end_pose 없음 — 드라이버·enable 확인", file=sys.stderr)
        return 1
    rec = {"on": False, "s": []}

    def on_js(m):
        if rec["on"] and len(m.position) >= 6:
            rec["s"].append((time.monotonic(), np.array(m.position[:6], float)))
    robot.node.create_subscription(JointState, "joint_states_single", on_js, 50)
    robot.spin(0.5)
    mode = "stream" if args.stream else "poscmd"
    out = ROOT / f"results/path_probe_{time.strftime('%Y%m%d_%H%M%S')}_{mode}.jsonl"
    print(f"기록: {out}")
    try:
        with open(out, "w", encoding="utf-8") as fh:
            q_prev = robot.joint_q()
            for name, x, y, z, yaw, _, qb, lo in plan:
                qa = robot.joint_q() if robot.joint_q() is not None else q_prev
                rec["s"], rec["on"] = [], True
                t0 = time.monotonic()
                if args.stream:
                    robot.stream_joints(qb, GRIP, joint_speed_deg_s=args.joint_speed)
                else:
                    robot.move(x / 1000, y / 1000, z / 1000, yaw, gripper=GRIP)
                robot.spin(0.3)
                rec["on"] = False
                qe = robot.joint_q()
                dev, tip_min, prog = analyse(rec["s"], qa, qb)
                row = {"move": name, "mode": mode, "target_mm": [x, y, z], "yaw_deg": round(math.degrees(yaw), 1),
                       "seconds": round(time.monotonic() - t0, 2), "samples": len(rec["s"]),
                       "dev_from_joint_interp_mm": None if dev is None else round(dev, 1),
                       "tip_min_mm": round(tip_min, 1), "tip_min_pred_mm": round(lo, 1),
                       "joint_progress_spread": round(prog, 3),
                       "end_joint_err_deg": round(float(np.max(np.abs(np.degrees(qe - qb)))), 2),
                       "qa_deg": np.degrees(qa).round(3).tolist(), "qb_deg": np.degrees(qb).round(3).tolist(),
                       "raw": [[round(t - t0, 4)] + np.degrees(qq).round(3).tolist() for t, qq in rec["s"]]}
                fh.write(json.dumps(row, ensure_ascii=False) + "\n")
                print(f"  {name:18s} {row['seconds']:5.1f}s  표본 {row['samples']:4d}  관절보간과 차이 최대 "
                      f"{row['dev_from_joint_interp_mm']} mm  손가락 끝 최저 {row['tip_min_mm']} (예측 {row['tip_min_pred_mm']}) mm  "
                      f"관절 진행률 어긋남 {row['joint_progress_spread']}  도착 관절 오차 {row['end_joint_err_deg']}°")
            for x, y, z, yaw in YAW_ONLY:
                t0 = time.monotonic()
                robot.move(x / 1000, y / 1000, z / 1000, yaw, gripper=GRIP)
                dt = time.monotonic() - t0
                q_ret = robot.joint_q()
                robot.spin(1.5)
                q_late = robot.joint_q()
                row = {"move": "yaw만", "yaw_deg": round(math.degrees(yaw), 1), "seconds": round(dt, 2),
                       "j6_at_return_deg": round(math.degrees(q_ret[5]), 2),
                       "j6_after_1_5s_deg": round(math.degrees(q_late[5]), 2)}
                fh.write(json.dumps(row, ensure_ascii=False) + "\n")
                print(f"  yaw → {row['yaw_deg']:6.1f}°  {dt:.1f}s  반환 시 관절6 {row['j6_at_return_deg']}°, "
                      f"1.5초 뒤 {row['j6_after_1_5s_deg']}° (차이 {abs(row['j6_after_1_5s_deg']-row['j6_at_return_deg']):.2f}°)")
    finally:
        print("영점으로 돌아간다.")
        robot.stop_event = None
        go_zero(robot, GRIP)
        robot.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
