#!/usr/bin/env python3
"""실험 전 교정 점검 (2026-11-10). 교정이 틀어졌으면 실험 전에 알아챈다.

2026-10-22 에 관절 1 영점이 8.2° 돌아가 카메라 좌표가 44 mm 빗나간 일이 있었다 (원인 불명 → 재발 가능).
보드에 말 하나만 두고 실행하면:
    1. 사진으로 말 위치 → 교정으로 로봇 좌표 → 계획대로 집는다 (집기 성공·물린 폭 기록)
    2. 기준 칸(기본 d3) 중앙에 놓고 영점으로 물러난다
    3. 다시 사진 → 놓인 위치와 목표의 차이 (mm)
판정하지 않고 값만 남긴다. 화면에는 참고 기준(5 mm)과 비교해 보여 준다.
뷰어(관찰 모드)나 텔레옵 서버가 카메라를 잡고 있어야 하고, 드라이버·enable 이 되어 있어야 한다.

    python -m experiment.precheck            # ★ 팔이 움직인다
    python -m experiment.precheck --dry      # 사진·계획만
결과: results/experiment/precheck_<시각>.json (+ 사진)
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

from experiment import scenario                     # noqa: E402
from experiment.live import EXP_DIR                  # noqa: E402
from experiment.runner import snapshot               # noqa: E402

REF_MM = 5.0        # 화면 참고용 (판정은 채점·사람이)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--target", default="d3", help="놓을 기준 칸")
    ap.add_argument("--dry", action="store_true")
    ap.add_argument("--camera-height", type=float, default=636.0)
    a = ap.parse_args()

    import planner as P
    from experiment.measure import analyze
    from place_calib import GRIP_OPEN, GRIP_RELEASE, go_zero, load_plane, wait_pose
    from robot_exec import BoardToRobot
    from plan_trial import make_planner, start_state, summary
    stamp = time.strftime("%Y%m%d_%H%M%S")
    odir = EXP_DIR / f"precheck_{stamp}"
    odir.mkdir(parents=True, exist_ok=True)
    tag = {"index": 0, "id": "precheck"}
    tf = BoardToRobot.load()
    rec = {"t": time.time(), "target_square": a.target, "calib": tf.meta}

    img = snapshot(odir / "before.png", tag, "before")
    an = analyze(img, a.camera_height) if img else {"ok": False, "why": "사진 없음"}
    if not an["ok"] or len(an["pieces"]) != 1:
        print(f"★ 보드에 말이 정확히 하나여야 한다 ({an.get('why') or str(len(an['pieces'])) + '개 보임'})")
        return 1
    b0 = an["pieces"][0]["board_mm"]
    src = tf.robot_mm(b0)
    tgt_b = scenario.cell_center_mm(a.target)
    dst = tf.robot_mm(tgt_b)
    rec.update(before=an, src_board_mm=b0, src_robot_mm=[round(v, 2) for v in src],
               target_board_mm=[round(v, 2) for v in tgt_b], target_robot_mm=[round(v, 2) for v in dst])
    print(f"말: 보드 ({b0[0]:.1f}, {b0[1]:.1f}) → 로봇 ({src[0]:.1f}, {src[1]:.1f})   목표 {a.target}: 로봇 ({dst[0]:.1f}, {dst[1]:.1f})")

    z_board = load_plane()
    pl = make_planner([], z_board, 0.032)
    pk = pl.plan_pick(src, np.zeros(6), None, None)
    print(f"pick  : {summary(pk)}")
    if not pk.ok:
        return 1
    h = pk.waypoints[-1]
    pc = pl.plan_place(dst, h.q, h.xyz, h.yaw)
    print(f"place : {summary(pc)}")
    if a.dry or not pc.ok:
        (odir / "precheck.json").write_text(json.dumps(rec, ensure_ascii=False, indent=1), encoding="utf-8")
        return 0 if pc.ok else 1

    import robot_exec as RE
    from board_robot_calib import Robot
    robot = Robot()
    if wait_pose(robot) is None:
        print("/end_pose 없음 — 드라이버·enable 확인", file=sys.stderr)
        return 1
    try:
        q0, xyz0, yaw0 = start_state(robot)
        pk = make_planner([], z_board, 0.032).plan_pick(src, q0, xyz0 if yaw0 is not None else None, yaw0)
        z_grasp = RE.pick_planned(robot, pk)
        width = RE.gripper_width(robot)
        rec.update(grasp_z_mm=round(z_grasp * 1000, 1), held_width_mm=None if width is None else round(width * 1000, 1))
        offset = z_grasp - z_board
        q0, xyz0, yaw0 = start_state(robot)
        pc = make_planner([], z_board, offset).plan_place(dst, q0, xyz0, yaw0 if yaw0 is not None else pk.yaw)
        placed = RE.place_planned(robot, pc, z_board, offset)
        rec["placed_robot_mm"] = [round(v, 2) for v in placed]
        robot.stream_joints(np.zeros(6), GRIP_RELEASE)
        go_zero(robot, GRIP_OPEN)
    except Exception as exc:                     # noqa: BLE001
        rec["error"] = str(exc)
        print(f"★ 동작 중 실패: {exc}")
    finally:
        robot.close()
    time.sleep(1.0)
    img2 = snapshot(odir / "after.png", tag, "after")
    an2 = analyze(img2, a.camera_height) if img2 else {"ok": False}
    rec["after"] = an2
    if an2.get("ok") and an2["pieces"]:
        p = min(an2["pieces"], key=lambda q: math.dist(q["board_mm"], tgt_b))
        err = math.dist(p["board_mm"], tgt_b)
        rec["place_error_mm"] = round(err, 2)
        print(f"\n놓인 위치 오차 {err:.1f} mm (참고 {REF_MM:.0f} mm 이하)  집을 때 폭 {rec.get('held_width_mm')} mm"
              + ("" if err <= REF_MM else "   ★ 교정이 틀어졌을 수 있다 — 재교정 검토"))
    (odir / "precheck.json").write_text(json.dumps(rec, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"기록: {odir / 'precheck.json'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
