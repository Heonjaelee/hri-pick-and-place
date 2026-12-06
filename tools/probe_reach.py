#!/usr/bin/env python3
"""top-down 자세로 팔이 실제로 갈 수 있는 xy 반경 범위를 잰다.

보드를 옮기기 전에 이걸 먼저 해야 한다. 보드는 깊이 269mm 가 필요한데,
작업 가능한 고리가 그보다 좁으면 어디에 놓아도 일부 칸은 못 쓴다.

먼 쪽 한계는 이미 안다 — 어깨(바닥에서 123mm) 기준 최대 434mm, 이동높이 238mm 에서
xy 반경 418mm. 모르는 것은 **가까운 쪽 한계**다. 지금까지 써 본 가장 가까운 거리는
반경 180mm 이고, 보드 전체를 쓰려면 126mm 까지 들어가야 한다.

팔만 움직이며 말은 쓰지 않는다. 그리퍼는 연 채로 둔다.
"""
from __future__ import annotations

import argparse
import math
import pathlib
import sys
import time

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

from board_robot_calib import Robot, TOP_DOWN_RPY
from place_calib import GRIP_OPEN, TCP_OFFSET, go_zero, wait_pose


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--radii", type=float, nargs="*",
                    default=[180, 170, 160, 150, 140, 130, 120, 110, 100],
                    help="시험할 xy 반경 mm (가까운 쪽을 찾는다)")
    ap.add_argument("--angles", type=float, nargs="*", default=[0.0, 47.0, -47.0],
                    help="시험할 방향 deg. 0=정면, ±47=보드 가까운 모서리 방향")
    ap.add_argument("--heights", type=float, nargs="*", default=[140.0, 238.0],
                    help="시험할 높이 mm (놓는높이, 이동높이)")
    ap.add_argument("--tol", type=float, default=5.0, help="도달 판정 허용 오차 mm")
    ap.add_argument("--speed", type=float, default=15.0)
    args = ap.parse_args()

    robot = Robot()
    if wait_pose(robot) is None:
        print("/end_pose 를 못 받았다. 드라이버·enable 확인.", file=sys.stderr)
        return 1

    yaw = TOP_DOWN_RPY[2]
    print("top-down 자세로 반경을 좁혀가며 도달 여부를 본다. 그리퍼는 연 채로 둔다.\n")
    print(f"{'반경':>6} {'방향':>6} {'높이':>6}   {'실제 도달 (x, y, z)':>24}  {'오차':>7}")
    print("-" * 62)

    limits: dict[tuple[float, float], float] = {}
    for ang in args.angles:
        for zh in args.heights:
            worst = None
            for r in sorted(args.radii, reverse=True):
                x = r * math.cos(math.radians(ang)) / 1000.0
                y = r * math.sin(math.radians(ang)) / 1000.0
                z = zh / 1000.0
                got = robot.move(x, y, z, yaw, gripper=GRIP_OPEN, speed_mm_s=args.speed)
                err = math.dist(got, (x, y, z)) * 1000.0
                ok = err <= args.tol
                print(f"{r:6.0f} {ang:6.0f}° {zh:6.0f}   "
                      f"({got[0]*1000:7.1f},{got[1]*1000:7.1f},{got[2]*1000:7.1f})  "
                      f"{err:6.1f}mm" + ("" if ok else "   ★ 도달 못함"))
                if ok:
                    worst = r
                else:
                    break
            limits[(ang, zh)] = worst
            print()

    print("=" * 62)
    print("방향·높이별 도달 가능한 최소 반경:")
    reachable = [v for v in limits.values() if v is not None]
    for (ang, zh), v in limits.items():
        print(f"  방향 {ang:+5.0f}°  높이 {zh:5.0f}mm  →  "
              + (f"반경 {v:.0f}mm 까지" if v else "시험한 범위에서 전부 실패"))
    if reachable:
        rmin = max(reachable)
        print(f"\n가장 제한적인 조건의 최소 반경 = {rmin:.0f} mm")
        usable = 418.0 - rmin
        print(f"이동높이 238mm 에서 쓸 수 있는 고리 폭 = 418 - {rmin:.0f} = {usable:.0f} mm")
        if usable >= 269:
            x_far = math.sqrt(418.0**2 - 138.0**2)
            print(f"→ 보드(269mm) 가 들어간다. 먼 변을 x={x_far:.0f}mm 에 두면 되고,")
            print(f"   지금 x=473mm 이므로 {473 - x_far:.0f}mm 당기면 된다.")
        else:
            print(f"→ 보드(269mm) 가 {269 - usable:.0f}mm 모자란다. "
                  f"약 {(269 - usable) / 33.63:.1f} 줄은 어디에 놓아도 못 쓴다.")
            print("   선택지: (1) 그만큼 포기 (2) 칸이 더 작은 보드 "
                  f"(한 변 {usable:.0f}mm 이하, 칸 {usable/8:.1f}mm)")

    go_zero(robot, GRIP_OPEN)
    robot.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
