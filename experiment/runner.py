#!/usr/bin/env python3
"""실험 진행 화면 (실험자용, 2026-11-10).

한 사람·한 시스템 블록을 진행한다. 시도마다:
    1. 배치 안내 → 실험자가 말을 놓고 Enter
    2. "전" 사진 (서버가 저장) → 말 위치 확인 → 표시 좌표 계산 (출발 물체·도착 칸)
    3. s  = 시작 (표시 켜짐, 시작 시각)
    4. e  = 끝 (성공 여부는 판정하지 않는다 — 원시값만), f = 실패 (사유 코드)
    5. "후" 사진 → 놓인 말·이웃 위치를 바로 보여 준다
기록: results/experiment/<세션>/trials.jsonl (시도마다 한 줄), meta.json (설정값 사본·해시), 사진.
휴대폰 영상: 블록 시작에 녹화를 켜고 이 화면을 찍게 한 뒤 Enter → 그 PC 시각을 meta.json "video" 에 남긴다.
시도마다 실험자가 "N번 시작" 이라고 말하고 s 를 누르므로, 영상 소리로 시도마다 다시 맞출 수 있다.
판정(성공·이웃 이동·서 있음·제한 시간)은 하지 않고 채점(experiment.score)에서 한다.

    python -m experiment.runner --participant P1 --system shared
    python -m experiment.runner --participant P1 --system teleop --resume 12
뷰어(stream_view) 또는 텔레옵 서버(baseline_server) 중 하나가 카메라를 잡고 있어야 사진이 찍힌다.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import pathlib
import shutil
import sys
import time

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from experiment import scenario                                    # noqa: E402
from experiment.live import CURRENT, EXP_DIR, SNAP_REQUEST          # noqa: E402

CONFIG_FILES = ("config/board_to_robot.yaml", "config/board_plane.yaml", "config/board_spec.yaml",
                "config/camera_left.yaml")
CODE_FILES = ("tools/planner.py", "tools/robot_exec.py", "tools/selection_bridge.py", "tools/stream_view.py",
              "tools/color_pieces.py", "tools/workspace.py", "tools/board_robot_calib.py", "tools/place_calib.py",
              "tools/video_stream.py", "baseline/server/baseline_server.py", "experiment/live.py")
FAIL_CODES = {
    "1": "timeout", "2": "drop", "3": "estop", "4": "wrong_source", "5": "wrong_destination",
    "6": "gesture", "7": "plan_refused", "8": "grasp_failed", "9": "collision", "0": "other",
}


def sha256(path: pathlib.Path) -> str | None:
    try:
        return hashlib.sha256(path.read_bytes()).hexdigest()[:16]
    except OSError:
        return None


def write_json_atomic(path: pathlib.Path, data: dict) -> None:
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=1), encoding="utf-8")
    os.replace(tmp, path)


def snapshot(path: pathlib.Path, trial: dict, kind: str, timeout: float = 6.0) -> pathlib.Path | None:
    """서버에 사진을 요청하고 저장될 때까지 기다린다."""
    path.unlink(missing_ok=True)
    write_json_atomic(SNAP_REQUEST, {"path": str(path), "trial": trial["index"], "layout": trial["id"],
                                     "kind": kind})
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if path.exists() and not SNAP_REQUEST.exists():
            return path
        time.sleep(0.1)
    SNAP_REQUEST.unlink(missing_ok=True)
    print("  ★ 사진이 안 찍혔다 — 뷰어나 텔레옵 서버가 켜져 있나?")
    return None


def clock_offset(samples: int = 5) -> dict:
    """헤드셋 시계 → PC 시계 차 (텔레옵 패킷 timestamp_ms 보정용). adb 왕복이 가장 짧은 표본을 쓴다."""
    import subprocess
    adb = str(ROOT.parent / "tools/bin/adb")
    best = None
    for _ in range(samples):
        t0 = time.time()
        try:
            out = subprocess.run([adb, "shell", "date +%s%N"], capture_output=True, text=True, timeout=3,
                                 stdin=subprocess.DEVNULL).stdout.strip()
            hs = int(out) / 1e9
        except (subprocess.SubprocessError, ValueError, OSError):
            continue
        t1 = time.time()
        rtt = t1 - t0
        if best is None or rtt < best[1]:
            best = ((t0 + t1) / 2 - hs, rtt)
    return {"t": time.time(), "offset_s": None if best is None else round(best[0], 4),
            "rtt_s": None if best is None else round(best[1], 4)}


def add_clock(meta_path: pathlib.Path) -> None:
    meta = json.loads(meta_path.read_text(encoding="utf-8"))
    c = clock_offset()
    meta.setdefault("clock", []).append(c)
    write_json_atomic(meta_path, meta)
    print(f"헤드셋 시계 차 {c['offset_s']} s (왕복 {c['rtt_s']} s)" if c["offset_s"] is not None
          else "★ 헤드셋 시계를 못 읽었다 (adb) — 텔레옵 시간 보정이 빠진다")


def add_video(meta_path: pathlib.Path, event: str, **extra) -> None:
    meta = json.loads(meta_path.read_text(encoding="utf-8"))
    meta.setdefault("video", []).append({"event": event, "t": time.time(),
                                         "local": time.strftime("%H:%M:%S"), **extra})
    write_json_atomic(meta_path, meta)


def teleop_to_zero() -> dict:
    """텔레옵 시도 뒤 팔을 영점으로 (2026-11-10). 텔레옵 서버의 홈 이동은 영점 → 시작 자세 한 방향뿐이라
    시도 뒤 팔이 보드 위에 남아 후 사진을 가리고, 다음 시도를 공통 시작 자세(영점)에서 못 한다.
    지금 자세(기울기 포함)를 그대로 둔 채 이동 높이 상한까지 수직으로 올린 뒤 관절 이동으로 영점에 간다.
    그리퍼 폭은 그대로 — 말을 쥔 채 끝났으면 떨어뜨리지 않는다. 참가자가 그립을 놓은 뒤에만 부른다
    (그립을 쥐고 있으면 텔레옵 서버도 명령을 보낸다)."""
    import math as _m
    import numpy as np
    sys.path.insert(0, str(ROOT / "tools"))
    import kinematics as K
    from board_robot_calib import Robot
    from place_calib import gripper_width, wait_pose
    out = {"t0": time.time()}
    r = Robot()
    try:
        if wait_pose(r) is None:
            out["error"] = "/end_pose 없음"
            return out
        r.spin(0.3)
        q = np.asarray(r.joint_q(), float)
        grip = gripper_width(r) or 0.05
        T = K.fk(q)
        out["from_mm"] = [round(float(v), 1) for v in T[:3, 3]]
        if T[2, 3] < 237.0 and _m.hypot(T[0, 3], T[1, 3]) > 150.0:
            for z in (237.0, 230.0, 220.0, 210.0, 200.0):        # 멀리 뻗으면 237 은 못 간다 (REACH_Z_MAX)
                if z <= T[2, 3]:
                    break
                Tl = T.copy()
                Tl[2, 3] = z
                ql, ok = K.ik(Tl, q)
                if ok:
                    r.stream_joints(ql, grip, joint_speed_deg_s=20)
                    out["lift_mm"] = z
                    break
        r.stream_joints(np.zeros(6), grip, joint_speed_deg_s=20)
        out["t1"] = time.time()
    finally:
        r.close()
    return out


def match(pieces: list[dict], square: str) -> tuple[dict | None, float | None]:
    """칸 중앙에 가장 가까운 검출 말과 거리 (mm)."""
    cx, cy = scenario.cell_center_mm(square)
    best = min(pieces, key=lambda p: (p["board_mm"][0] - cx) ** 2 + (p["board_mm"][1] - cy) ** 2, default=None)
    if best is None:
        return None, None
    return best, ((best["board_mm"][0] - cx) ** 2 + (best["board_mm"][1] - cy) ** 2) ** 0.5


def report_layout(an: dict, trial: dict) -> list[str]:
    """배치 확인 (판정이 아니라 안내): 놓아야 할 칸마다 가장 가까운 말까지 거리."""
    lines, warn = [], []
    for role, sq in [("출발", trial["src"])] + [("이웃", n) for n in trial["neighbors"]]:
        p, d = match(an["pieces"], sq)
        lines.append(f"    {role} {sq}: " + ("검출 없음" if p is None else f"{d:5.1f} mm ({p['square']})"))
        if p is None or d > 5:          # 배치 견고성을 ±5 mm 로 확인했다 (layout_eval)
            warn.append(f"{role} {sq}")
    p, d = match(an["pieces"], trial["dst"])
    if p is not None and d < scenario.CELL * 0.6:
        warn.append(f"목적지 {trial['dst']} 에 말이 있음")
    extra = len(an["pieces"]) - 1 - len(trial["neighbors"])
    if extra > 0:
        warn.append(f"말이 {extra}개 더 보임")
    print("\n".join(lines))
    return warn


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--participant", required=True)
    ap.add_argument("--system", required=True, choices=["shared", "teleop"])
    ap.add_argument("--session", default=None, help="세션 폴더 이름 (기본: 날짜_참가자_시스템)")
    ap.add_argument("--resume", type=int, default=1, help="이 번호의 시도부터")
    ap.add_argument("--camera-height", type=float, default=636.0)
    a = ap.parse_args()

    from experiment.measure import analyze, cell_polygon_px
    trials = scenario.order(a.participant, a.system)
    name = a.session or f"{time.strftime('%Y%m%d')}_{a.participant}_{a.system}"
    sdir = EXP_DIR / name
    (sdir / "img").mkdir(parents=True, exist_ok=True)
    meta_path = sdir / "meta.json"
    if not meta_path.exists():
        (sdir / "config").mkdir(exist_ok=True)
        for f in CONFIG_FILES:
            if (ROOT / f).exists():
                shutil.copy(ROOT / f, sdir / "config" / pathlib.Path(f).name)
        write_json_atomic(meta_path, {
            "participant": a.participant, "system": a.system, "created": time.strftime("%Y-%m-%d %H:%M:%S"),
            "order": trials, "code_sha256": {f: sha256(ROOT / f) for f in CODE_FILES},
            "config_sha256": {f: sha256(ROOT / f) for f in CONFIG_FILES},
            "camera_height_mm": a.camera_height, "fail_codes": FAIL_CODES})
    log_path = sdir / "trials.jsonl"
    add_clock(meta_path)
    print(f"세션 {sdir}  ({a.participant}, {a.system}, 시도 {len(trials)}개)\n"
          f"실패 코드: " + ", ".join(f"{k}={v}" for k, v in FAIL_CODES.items()))
    input("\n휴대폰 녹화를 켜고, 휴대폰이 이 화면을 찍는 상태에서 Enter: ")
    add_video(meta_path, "sync", session=name, resume=a.resume)
    print(f"\n    ████  {name}  시도 {a.resume}부터  {time.strftime('%H:%M:%S')}  ████\n"
          "    (이 화면이 영상에 1초 이상 찍히게 한 뒤 휴대폰을 실험 장면으로 돌린다)")

    for t in trials[a.resume - 1:]:
        tag = f"[{t['index']}/{len(trials)}] {t['kind']} {t['id']} (회 {t['rep']})"
        print(f"\n━━ {tag}  {t['src']} → {t['dst']}   이웃 {t['neighbors'] or '없음'}  {t['note']}")
        write_json_atomic(CURRENT, {"session": name, "participant": a.participant, "system": a.system,
                                    "trial": t, "state": "setup"})
        rec = {"session": name, "participant": a.participant, "system": a.system, "trial": t,
               "t_setup": time.time()}
        # 배치 → 전 사진 → 확인
        while True:
            cmd = input("  말을 놓고 Enter (q=그만): ").strip().lower()
            if cmd == "q":
                CURRENT.unlink(missing_ok=True)
                return 0
            img = snapshot(sdir / "img" / f"{t['index']:02d}_{t['id']}_before.png", t, "before")
            if img is None:
                continue
            an = analyze(img, a.camera_height)
            if not an["ok"]:
                print(f"  ★ {an['why']} — 다시")
                continue
            warn = report_layout(an, t)
            if warn and input(f"  ★ 확인 필요: {', '.join(warn)} — 그래도 진행? (y/N) ").strip().lower() != "y":
                continue
            break
        src, _ = match(an["pieces"], t["src"])
        overlay = {"dst_poly_px": cell_polygon_px(an["quad_px"], t["dst"])}
        if src is not None:
            overlay.update(src_px=src["silhouette_px"], src_r_px=max(25.0, src["radius_px"] * 1.6))
        rec.update(before_img=str(img.relative_to(sdir)), before=an, overlay=overlay)
        write_json_atomic(CURRENT, {"session": name, "participant": a.participant, "system": a.system,
                                    "trial": t, "state": "ready", "overlay": overlay})
        # 시작
        while input(f"  \"{t['index']}번 시작\" 이라고 말하면서 s: ").strip().lower() != "s":
            pass
        rec["t_start"] = time.time()
        write_json_atomic(CURRENT, {"session": name, "participant": a.participant, "system": a.system,
                                    "trial": t, "state": "running", "overlay": overlay, "t_start": rec["t_start"]})
        print("  시작 — 표시 켜짐.  e = 끝,  f = 실패")
        while True:
            cmd = input("  > ").strip().lower()
            if cmd == "e":
                rec.update(t_end=time.time(), outcome="ended")
                break
            if cmd == "f":
                code = input("  실패 코드: ").strip()
                rec.update(t_end=time.time(), outcome="failed", fail_code=FAIL_CODES.get(code, "other"),
                           fail_note=input("  메모 (선택): ").strip())
                break
            print(f"    경과 {time.time() - rec['t_start']:.0f} s")
        print(f"  시간 {rec['t_end'] - rec['t_start']:.1f} s")
        if a.system == "teleop":
            input("  참가자가 그립을 놓았으면 Enter → 팔을 영점으로 (★ 팔이 움직인다): ")
            rec["zero_return"] = teleop_to_zero()
            print("    영점 복귀" + (f" 실패: {rec['zero_return']['error']}" if "error" in rec["zero_return"]
                                  else f" {rec['zero_return']['t1'] - rec['zero_return']['t0']:.1f} s"))
        write_json_atomic(CURRENT, {"session": name, "participant": a.participant, "system": a.system,
                                    "trial": t, "state": "done"})
        # 후 사진 — 판정 없이 위치만 보여 준다
        input("  팔이 물러나면 Enter (후 사진): ")
        img2 = snapshot(sdir / "img" / f"{t['index']:02d}_{t['id']}_after.png", t, "after")
        if img2 is not None:
            an2 = analyze(img2, a.camera_height)
            rec.update(after_img=str(img2.relative_to(sdir)), after=an2)
            if an2["ok"]:
                p, d = match(an2["pieces"], t["dst"])
                print("    놓인 말: " + ("검출 없음" if p is None else
                                     f"칸 중심에서 {d:.1f} mm, 추정 높이 {p['est_height_mm']} mm"))
                for n in t["neighbors"]:
                    q0, _ = match(an["pieces"], n)
                    q1, _ = match(an2["pieces"], n)
                    if q0 and q1:
                        mv = ((q1["board_mm"][0] - q0["board_mm"][0]) ** 2 +
                              (q1["board_mm"][1] - q0["board_mm"][1]) ** 2) ** 0.5
                        print(f"    이웃 {n}: {mv:.1f} mm 움직임")
        rec["note"] = input("  메모 (선택, Enter): ").strip()
        with open(log_path, "a", encoding="utf-8") as fh:
            fh.write(json.dumps(rec, ensure_ascii=False) + "\n")
    CURRENT.unlink(missing_ok=True)
    add_clock(meta_path)
    add_video(meta_path, "block_end",
              file=input("\n블록 끝. 휴대폰 녹화를 끄고 영상 파일 이름 (모르면 Enter, 나중에 meta.json 에 적어도 된다): ").strip())
    print("NASA-TLX 를 받으세요 (종이 → 나중에 results/experiment/surveys/nasa_tlx.csv).")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
