#!/usr/bin/env python3
"""말 없이 하는 위치 점검 (2026-11-10). precheck 가 집기에 실패할 때 쓴다.

precheck 는 교정으로 말 위치를 정해 집으므로, 교정이 틀어지면 빈손으로 닫히고 끝난다.
여기서는 거꾸로 로봇이 아는 좌표 (X,Y) 로 가서 그리퍼를 연 채 집는 높이까지 내려가고,
사람이 손가락 사이 보드 위에 말을 세우면 닫았다 열어 말을 손가락 중앙에 맞춘 뒤 물러난다.
사진으로 그 말의 보드 좌표를 재면 "로봇이 (X,Y) 라고 아는 곳"이 교정으로는 어디인지 나온다.
여러 점의 오차가 로봇 원점 둘레로 같은 각도만큼 돌아 있으면 관절 1 영점이 바뀐 것이다 (10-22 처럼).

    python -m experiment.point_check                  # 기본 세 점 (★ 팔이 움직인다)
    python -m experiment.point_check --xy 292 60      # 한 점
    python -m experiment.point_check --calib --rot-guess -9.57 [--extra <이전 points.json>]
        재교정: 10-22 교정점의 보드 좌표 8곳에 가도록 로봇 좌표를 고르고 (지금 교정 뒤에 원점 둘레
        --rot-guess° 를 더한 추정), 잰 대응점(+ --extra)으로 닮음변환을 맞춰 config/board_to_robot.yaml 에
        저장한다. 이전 파일은 .cache/oneoff 에 남긴다. 측정 방식은 place_calib 와 같고 사진만 뷰어로 찍는다.
결과: results/experiment/point_check_<시각>/points.json (+ 사진)
뷰어(관찰 모드)나 텔레옵 서버가 카메라를 잡고 있어야 하고, 드라이버·enable 이 되어 있어야 한다.
보드에는 말이 없어야 한다.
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

from experiment.live import EXP_DIR                  # noqa: E402
from experiment.runner import snapshot               # noqa: E402

# 10-22 교정점 가운데 로봇 원점에서 보는 각도가 고르게 퍼진 셋 (-9°, +12°, +26°)
DEFAULT_POINTS = [(258.0, -42.0), (292.0, 60.0), (258.0, 125.0)]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--xy", type=float, nargs=2, action="append", help="로봇 좌표 mm (여러 번 줄 수 있다)")
    ap.add_argument("--camera-height", type=float, default=636.0)
    ap.add_argument("--calib", action="store_true", help="재교정 (대응점을 모아 맞추고 저장)")
    ap.add_argument("--rot-guess", type=float, default=0.0, help="재교정 점 고를 때 더할 회전 추정 (°)")
    ap.add_argument("--extra", action="append", default=[], help="함께 쓸 이전 points.json")
    a = ap.parse_args()
    points = a.xy or DEFAULT_POINTS

    import robot_exec as RE
    from board_robot_calib import Robot
    from experiment.measure import analyze
    from place_calib import GRIP_CLOSED, GRIP_OPEN, load_plane, lower_until_touch, vertical, vertical_speed, wait_pose
    from plan_trial import make_planner, start_state
    from robot_exec import BoardToRobot

    tf = BoardToRobot.load()
    z_board = load_plane()
    if a.calib and not a.xy:
        import yaml
        th = math.radians(a.rot_guess)
        pairs = yaml.safe_load((ROOT / "config/board_to_robot.yaml").read_text())["pairs"]
        points = []
        for pr in pairs:
            x, y = tf.robot_mm(pr["board_mm"])[:2]
            points.append((round(math.cos(th) * x - math.sin(th) * y, 1), round(math.sin(th) * x + math.cos(th) * y, 1)))
    odir = EXP_DIR / f"point_check_{time.strftime('%Y%m%d_%H%M%S')}"
    odir.mkdir(parents=True, exist_ok=True)
    rec = {"t": time.time(), "calib": tf.meta, "points": []}
    robot = Robot()
    if wait_pose(robot) is None:
        print("/end_pose 없음 — 드라이버·enable 확인", file=sys.stderr)
        return 1
    vs = vertical_speed(0.0)
    try:
        for k, (x, y) in enumerate(points, 1):
            print(f"\n━━ 점 {k}/{len(points)}: 로봇 ({x:.0f}, {y:.0f}) mm")
            q0, xyz0, yaw0 = start_state(robot)
            plan = make_planner([], z_board, 0.032).plan_pick((x, y), q0, xyz0 if yaw0 is not None else None, yaw0)
            if not plan.ok:
                print(f"  계획 거부: {plan.why}")
                continue
            i = RE._descend_index(plan)
            d = plan.waypoints[i]
            RE._transit(robot, plan.waypoints[:i], GRIP_OPEN, 0.0, None)
            here = robot.xyz()
            z_at, touched = lower_until_touch(robot, d.xyz[0] / 1000, d.xyz[1] / 1000, here[2],
                                              GRIP_OPEN, d.xyz[2] / 1000, fast_speed=vs, yaw=d.yaw)
            at = robot.xyz()
            input("  손가락 사이 보드 위에 말을 세우고 손을 뺀 뒤 Enter: ")
            robot._publish(at[0], at[1], z_at, d.yaw, GRIP_CLOSED)
            time.sleep(1.5)
            robot._publish(at[0], at[1], z_at, d.yaw, GRIP_OPEN)
            time.sleep(1.0)
            vertical(robot, plan.approach_z / 1000.0, GRIP_OPEN, vs, yaw=d.yaw)
            robot.stream_joints(np.zeros(6), GRIP_OPEN)
            time.sleep(1.0)
            img = snapshot(odir / f"p{k}.png", {"index": k, "id": "point_check"}, "after")
            an = analyze(img, a.camera_height) if img else {"ok": False, "why": "사진 없음"}
            p = {"cmd_robot_mm": [x, y], "flange_at_mm": [round(v * 1000, 2) for v in at],
                 "touched": bool(touched)}
            if an.get("ok") and len(an["pieces"]) == 1:
                b = an["pieces"][0]["board_mm"]
                pred = tf.robot_mm(b)
                err = (pred[0] - at[0] * 1000, pred[1] - at[1] * 1000)
                ang = math.degrees(math.atan2(pred[1], pred[0]) - math.atan2(at[1], at[0]))
                p.update(board_mm=b, calib_robot_mm=[round(v, 2) for v in pred],
                         err_mm=[round(v, 2) for v in err], err_norm_mm=round(math.hypot(*err), 2),
                         angle_deg=round(ang, 2),
                         radial_mm=round(math.hypot(*pred[:2]) - math.hypot(at[0] * 1000, at[1] * 1000), 2))
                print(f"  교정으로 본 위치 ({pred[0]:.1f}, {pred[1]:.1f}) mm → 오차 {p['err_norm_mm']:.1f} mm "
                      f"(원점 둘레 각도 {ang:+.2f}°, 반지름 방향 {p['radial_mm']:+.1f} mm)")
            else:
                p["why"] = an.get("why") or f"말 {len(an.get('pieces', []))}개 보임"
                print(f"  ★ 측정 못 함: {p['why']}")
            rec["points"].append(p)
            input("  말을 보드에서 치우고 Enter: ")
    finally:
        robot.close()
        (odir / "points.json").write_text(json.dumps(rec, ensure_ascii=False, indent=1), encoding="utf-8")
    if a.calib:
        return fit_and_save(rec, a.extra, odir)
    angs = [p["angle_deg"] for p in rec["points"] if "angle_deg" in p]
    if angs:
        print(f"\n각도 오차 {', '.join(f'{v:+.2f}°' for v in angs)} — 모두 비슷하면 관절 1 영점이 그만큼 돈 것")
    print(f"기록: {odir / 'points.json'}")
    return 0


def fit_and_save(rec: dict, extra: list[str], odir: pathlib.Path) -> int:
    """잰 대응점 (보드 mm ↔ 실제 플랜지 mm) 으로 닮음변환을 맞추고 place_calib fit 과 같은 형식으로 저장."""
    import shutil
    import yaml
    from board_robot_calib import fit_similarity
    from place_calib import load_plane
    pts = [p for p in rec["points"] if "board_mm" in p]
    for f in extra:
        pts += [p for p in json.loads(pathlib.Path(f).read_text(encoding="utf-8"))["points"] if "board_mm" in p]
    if len(pts) < 4:
        print(f"대응점 {len(pts)}개 — 4개 이상 필요", file=sys.stderr)
        return 1
    board = np.array([p["board_mm"] for p in pts], float)
    rob = np.array([p["flange_at_mm"][:2] for p in pts], float)
    Rot, scale, t, res = fit_similarity(board, rob)
    theta = math.degrees(math.atan2(Rot[1, 0], Rot[0, 0]))
    loo = []
    for i in range(len(pts)):
        k = np.arange(len(pts)) != i
        R2, s2, t2, _ = fit_similarity(board[k], rob[k])
        loo.append(float(np.linalg.norm(s2 * R2 @ board[i] + t2 - rob[i])))
    print(f"\n== 재교정 ({len(pts)}쌍) ==  회전 {theta:+.3f}°  배율 {scale:.4f}  이동 ({t[0]:.2f}, {t[1]:.2f}) mm")
    print(f"  잔차 평균 {res.mean():.2f} / 최대 {res.max():.2f} mm   한 점 빼기 교차검증 평균 {np.mean(loo):.2f} / 최대 {max(loo):.2f} mm")
    for p, e, l in zip(pts, res, loo):
        print(f"    로봇({p['flange_at_mm'][0]:6.1f},{p['flange_at_mm'][1]:6.1f}) ↔ 보드({p['board_mm'][0]:6.1f},{p['board_mm'][1]:6.1f})"
              f"  잔차 {e:4.2f}  교차 {l:4.2f} mm")
    path = ROOT / "config/board_to_robot.yaml"
    backup = ROOT.parent / ".cache/oneoff" / f"board_to_robot_before_{time.strftime('%Y%m%d_%H%M%S')}.yaml"
    shutil.copy(path, backup)
    out = {
        "status": "measured", "method": "place_and_retreat (point_check, 뷰어 사진)",
        "date": time.strftime("%Y-%m-%d %H:%M:%S"), "model": "similarity_2d", "board_mm": 269.0,
        "board_plane_z_m": load_plane(), "rotation_deg": round(float(theta), 3), "scale": round(float(scale), 5),
        "reflection": bool(np.linalg.det(Rot) < 0),
        "translation_mm": [round(float(t[0]), 2), round(float(t[1]), 2)],
        "residual_mm": {"mean": round(float(res.mean()), 2), "max": round(float(res.max()), 2)},
        "loo_mm": {"mean": round(float(np.mean(loo)), 2), "max": round(float(max(loo)), 2)},
        "pairs": [{"board_mm": [round(float(b[0]), 1), round(float(b[1]), 1)],
                   "robot_mm": [round(float(r[0]), 1), round(float(r[1]), 1)]} for b, r in zip(board, rob)],
        "source": str(odir.resolve()),
        "note": "robot_xy_mm = scale * R(rotation) @ board_xy_mm + translation",
    }
    path.write_text(yaml.safe_dump(out, allow_unicode=True, sort_keys=False))
    print(f"  저장: {path}   (이전: {backup})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
