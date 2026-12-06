#!/usr/bin/env python3
"""경로 계획기 실기 시험 — 로봇 좌표로만 (카메라·보드 교정 없이). 실험 2(grip_depth_trial) 와 같은 방식.

장애물(이웃 말)도 로봇 좌표로 준다. 매 이동마다 계획을 세우고 그대로 실행한다:
    pick_planned → place_planned → 관절 스트리밍으로 영점 → (A↔B 바꿔) 반복

    # 1) 빈 그리퍼를 그 위 205 mm 에 세운다 → 그 바로 아래에 말을 놓는다 (이웃, A 순서로)
    python tools/plan_trial.py present --at 280,-33.6
    python tools/plan_trial.py present --at 280,0
    # 2) 계획만 보기 / 실행
    python tools/plan_trial.py run --dry
    python tools/plan_trial.py run --reps 1
결과: results/plan_trial_YYYYmmdd.jsonl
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
import planner as P  # noqa: E402

A = (280.0, 0.0)
B = (280.0, 60.0)
NEIGHBORS = [(280.0, -33.6)]       # A 의 로봇 y 쪽 한 칸 옆 — 편한 자세의 손가락 축과 같은 방향
PRESENT_Z = 0.205
GRASP_RAISE = 0.032


def xy(s: str) -> tuple[float, float]:
    x, y = s.split(",")
    return float(x), float(y)


def make_planner(neighbors, z_board: float, offset: float) -> P.Planner:
    grasp_z = (z_board + offset) * 1000.0
    g = P.PIECE_H - (grasp_z - P.FINGERTIP - P.BOARD_Z)
    return P.Planner(neighbors, grasp_z, g)


def summary(plan) -> str:
    if not plan.ok:
        return f"계획 실패: {plan.reason}"
    axis = (math.degrees(plan.yaw) - 90.0) % 180.0
    return (f"yaw {math.degrees(plan.yaw):6.1f}° (손가락 축 {axis:5.1f}°)  경계 {plan.approach_z:.0f} → "
            f"{plan.low_z:.1f} → {plan.after_z:.0f} mm  {plan.route}  여유 {plan.min_clear_mm:.1f} mm  "
            f"관절 이동 {plan.joint_travel_deg:.0f}°  기울기 {plan.max_tilt_deg:.1f}°")


def start_state(robot):
    robot.spin(0.3)
    q = robot.joint_q()
    T = K.fk(q)
    yaw = math.atan2(T[1, 0], T[0, 0]) if P.tilt_deg(T) < 5.0 else None
    return np.asarray(q, float), tuple(T[:3, 3]), yaw


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["present", "run"])
    ap.add_argument("--at", type=xy, help="present: 이 로봇 xy (mm) 위에 선다")
    ap.add_argument("--src", type=xy, default=A)
    ap.add_argument("--dst", type=xy, default=B)
    ap.add_argument("--neighbors", default=";".join(f"{x},{y}" for x, y in NEIGHBORS),
                    help="이웃 말 로봇 xy, ';' 로 구분 (빈 문자열 = 없음)")
    ap.add_argument("--reps", type=int, default=1, help="A→B→A 왕복 횟수")
    ap.add_argument("--dry", action="store_true", help="계획만 출력, 움직이지 않음")
    args = ap.parse_args()
    neighbors = [xy(s) for s in args.neighbors.split(";") if s.strip()]

    from place_calib import GRIP_OPEN, GRIP_RELEASE, go_zero, load_plane, travel, wait_pose
    z_board = load_plane()

    if args.cmd == "run" and args.dry:
        pl = make_planner(neighbors, z_board, GRASP_RAISE)
        q, xyz, yaw = np.zeros(6), None, None
        for src, dst in ((args.src, args.dst), (args.dst, args.src)):
            pk = pl.plan_pick(src, q, xyz, yaw)
            print(f"pick  {src} : {summary(pk)}")
            if not pk.ok:
                return 1
            h = pk.waypoints[-1]
            pc = pl.plan_place(dst, h.q, h.xyz, h.yaw)
            print(f"place {dst} : {summary(pc)}")
            if not pc.ok:
                return 1
        return 0

    from board_robot_calib import Robot
    import robot_exec as RE
    robot = Robot()
    if wait_pose(robot) is None:
        print("/end_pose 없음 — 드라이버·enable 확인", file=sys.stderr)
        return 1
    try:
        if args.cmd == "present":
            if args.at is None:
                print("--at x,y 가 필요하다", file=sys.stderr)
                return 1
            q0, _, _ = start_state(robot)
            x, y = args.at
            yaw = K.comfortable_yaw(x / 1000, y / 1000)
            qb, ok = P.ik_top_down(x, y, PRESENT_Z * 1000, yaw)
            robot.stream_joints(qb, GRIP_OPEN)
            robot.move(x / 1000, y / 1000, PRESENT_Z, yaw, gripper=GRIP_OPEN)
            print(f"그리퍼가 ({x:.1f}, {y:.1f}) mm 위 {PRESENT_Z*1000:.0f} mm 에 있다. 손가락 사이 바로 아래에 말을 놓을 것.")
            return 0

        out = ROOT / f"results/plan_trial_{time.strftime('%Y%m%d')}.jsonl"
        print(f"기록: {out}   이웃 {neighbors}")
        src, dst = args.src, args.dst
        for rep in range(1, args.reps + 1):
            for _ in range(2):
                t0 = time.monotonic()
                pl = make_planner(neighbors, z_board, GRASP_RAISE)
                q0, xyz0, yaw0 = start_state(robot)
                pk = pl.plan_pick(src, q0, xyz0 if yaw0 is not None else None, yaw0)
                print(f"pick  {src} : {summary(pk)}")
                if not pk.ok:
                    return 1
                z_grasp = RE.pick_planned(robot, pk)
                held_w = RE.gripper_width(robot)
                offset = z_grasp - z_board
                pl = make_planner(neighbors, z_board, offset)
                q0, xyz0, yaw0 = start_state(robot)
                pc = pl.plan_place(dst, q0, xyz0, yaw0 if yaw0 is not None else pk.yaw)
                print(f"place {dst} : {summary(pc)}")
                if not pc.ok:
                    print("  들고 있다 — 손으로 받아 줄 것", file=sys.stderr)
                    return 1
                placed = RE.place_planned(robot, pc, z_board, offset)
                robot.stream_joints(np.zeros(6), GRIP_RELEASE)
                go_zero(robot, GRIP_OPEN)
                row = {"time": time.strftime("%H:%M:%S"), "rep": rep, "src_mm": list(src), "dst_mm": list(dst),
                       "neighbors_mm": [list(n) for n in neighbors],
                       "grasp_z_mm": round(z_grasp * 1000, 1),
                       "held_width_mm": None if held_w is None else round(held_w * 1000, 1),
                       "placed_robot_mm": [round(v, 1) for v in placed],
                       "seconds": round(time.monotonic() - t0, 1),
                       "pick_plan": {k: v for k, v in pk.to_dict().items() if k != "waypoints"},
                       "place_plan": {k: v for k, v in pc.to_dict().items() if k != "waypoints"}}
                with open(out, "a", encoding="utf-8") as fh:
                    fh.write(json.dumps(row, ensure_ascii=False) + "\n")
                print(f"  회차 {rep} {src}→{dst}: 폭 {row['held_width_mm']} mm, 놓은 위치 {row['placed_robot_mm']}, "
                      f"{row['seconds']:.0f} 초")
                src, dst = dst, src
        return 0
    finally:
        robot.close()


if __name__ == "__main__":
    raise SystemExit(main())
