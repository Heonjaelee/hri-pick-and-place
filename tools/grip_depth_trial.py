#!/usr/bin/env python3
"""실험 2 — 잡는 깊이 g 정하기. 카메라·보드 교정 없이 로봇 좌표로만 한다.

    # 1) 빈 그리퍼를 A 위(손가락 끝 보드 위 약 69mm)에 세운다 → 그 바로 아래에 말을 놓는다
    python tools/grip_depth_trial.py present
    # 2) g 로 A→B, B→A 를 reps 번 왕복. 끝나면 초기 자세.
    python tools/grip_depth_trial.py run --g 12 --reps 3
    # 손가락 끝 높이를 자로 재고 싶으면: 집는 높이에서 그리퍼를 닫기 전에 멈춘다
    python tools/grip_depth_trial.py show --g 12

g = 말 꼭대기에서 손가락 끝까지 (mm). 집는 높이 = 보드면 + (H - g) - 4.3
  (보드면 높이에서 집으면 손가락 끝이 로봇 z 4.3mm — 보드면이 로봇 z 0 이라는 가정)
결과: results/grip_depth_YYYYmmdd.jsonl (회차마다 그리퍼 폭, 들어올림, 놓은 위치)
"""
from __future__ import annotations

import argparse
import json
import pathlib
import sys
import time

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

H_MM = 48.0
FINGERTIP_AT_PLANE_MM = 4.3
A = (0.280, 0.000)
B = (0.280, 0.060)
PRESENT_Z = 0.205


def raise_for(g_mm: float) -> float:
    return (H_MM - g_mm - FINGERTIP_AT_PLANE_MM) / 1000.0


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["present", "run", "show"])
    ap.add_argument("--g", type=float, default=12.0)
    ap.add_argument("--reps", type=int, default=3)
    args = ap.parse_args()

    from board_robot_calib import Robot, StopRequested, TOP_DOWN_RPY
    from place_calib import (GRIP_OPEN, go_zero, gripper_width, load_plane,
                             lower_until_touch, travel, vertical_speed, wait_pose)
    from robot_exec import pick_at, place_at

    robot = Robot()
    if wait_pose(robot) is None:
        print("/end_pose 없음 — 드라이버·enable 확인", file=sys.stderr)
        return 1
    z_board = load_plane()
    yaw = TOP_DOWN_RPY[2]
    try:
        if args.cmd == "present":
            travel(robot, A[0], A[1], PRESENT_Z, GRIP_OPEN, 0.0)
            print(f"그리퍼가 A {tuple(round(v*1000) for v in A)} mm 위에 있다. 손가락 사이 바로 아래에 말을 놓을 것.")
            print("놓았으면 run 을 실행한다 (팔은 이 자리에 머문다).")
            robot.close()
            return 0
        if args.cmd == "show":
            floor = z_board + raise_for(args.g)
            travel(robot, A[0], A[1], PRESENT_Z, GRIP_OPEN, 0.0)
            z, touched = lower_until_touch(robot, A[0], A[1], PRESENT_Z, GRIP_OPEN, floor,
                                           fast_speed=vertical_speed(0.0))
            print(f"g={args.g:.0f}: 집는 높이 {z*1000:.1f} mm 에서 멈췄다 (닫지 않음). "
                  f"손가락 끝이 보드에서 몇 mm 인지 재 볼 것. 예상 {H_MM - args.g:.0f} mm.")
            robot.close()
            return 0

        out = ROOT / f"results/grip_depth_{time.strftime('%Y%m%d')}.jsonl"
        r = raise_for(args.g)
        print(f"g={args.g:.0f} mm → 보드면 +{r*1000:.1f} mm 에서 집는다. 기록: {out}")
        for i in range(args.reps):
            for src, dst in ((A, B), (B, A)):
                t0 = time.monotonic()
                z_grasp = pick_at(robot, src[0], src[1], z_board, raise_m=r)
                w = gripper_width(robot)
                placed = place_at(robot, dst[0], dst[1], z_board, hold_offset=z_grasp - z_board)
                row = {"time": time.strftime("%H:%M:%S"), "g_mm": args.g, "rep": i + 1,
                       "src_mm": [v * 1000 for v in src], "dst_mm": [v * 1000 for v in dst],
                       "grasp_z_mm": round(z_grasp * 1000, 1),
                       "held_width_mm": round(w * 1000, 1) if w else None,
                       "placed_robot_mm": [round(v, 1) for v in placed],
                       "seconds": round(time.monotonic() - t0, 1)}
                with out.open("a") as f:
                    f.write(json.dumps(row, ensure_ascii=False) + "\n")
                print(f"  회차 {i+1} {src}→{dst}: 폭 {row['held_width_mm']} mm, {row['seconds']} 초")
    except StopRequested:
        robot.hold_here()
        print("정지", file=sys.stderr)
    except (RuntimeError, ValueError) as e:
        print(f"중단: {e}", file=sys.stderr)
    except KeyboardInterrupt:
        robot.hold_here()
        print("\n중단 — 그 자리에 세웠다.", file=sys.stderr)
        robot.close()
        return 1
    go_zero(robot, GRIP_OPEN)
    robot.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
