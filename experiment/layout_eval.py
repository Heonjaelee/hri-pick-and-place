#!/usr/bin/env python3
"""배치 평가 (2026-11-10) — 배치를 고른 근거를 숫자로 남긴다 (로봇 없음, 계획기만).

배치마다:
    공칭     칸 중앙 그대로 계획 → 경로 종류, 최소 여유 (mm), 관절 한계 여유 (°, 영점 자세 제외)
    이웃 효과 이웃을 뺀 같은 배치와 비교 → 집기·놓기 yaw 가 바뀌었는지, 경로가 direct 가 아닌지
    견고성   출발 말·이웃 말을 각각 반지름 PERTURB_MM 안에서 무작위로 옮겨 K 번 계획 → 계획 가능 비율
             (PERTURB_MM 5 = 교정 한 점 빼기 교차검증 최대 3.8 mm + 놓는 오차 여유)
도착은 칸 중앙 그대로 (참가자가 칸을 고르면 계획기는 칸 중앙으로 간다).

    python -m experiment.layout_eval                 # scenario 의 배치 전부, 표 출력
    python -m experiment.layout_eval --k 20 --csv results/experiment/layout_eval.csv
"""
from __future__ import annotations

import argparse
import math
import pathlib
import random
import sys

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

PERTURB_MM = 5.0
_CTX = {}


def _ctx():
    if not _CTX:
        import planner as P
        import kinematics as K
        from place_calib import load_plane
        from robot_exec import BoardToRobot
        tf = BoardToRobot.load()
        gz = (load_plane() + 0.032) * 1000.0
        _CTX.update(P=P, K=K, tf=tf, gz=gz, g=P.PIECE_H - (gz - P.FINGERTIP - P.BOARD_Z))
    return _CTX


def robot_xy(square: str, jitter: tuple[float, float] = (0.0, 0.0)) -> np.ndarray:
    from experiment.scenario import cell_center_mm
    c = _ctx()
    x, y = cell_center_mm(square)
    return np.array(c["tf"].robot_mm((x + jitter[0], y + jitter[1])))[:2]


def plan(src_xy, dst_xy, nb_xy) -> dict:
    """집기→놓기 한 번. ok, 이유, 경로, yaw, 여유, 관절 여유."""
    c = _ctx()
    P, K = c["P"], c["K"]
    pl = P.Planner(list(nb_xy), c["gz"], c["g"])
    pk = pl.plan_pick(tuple(src_xy), np.zeros(6), None, None)
    if not pk.ok:
        return {"ok": False, "why": "pick: " + pk.reason}
    h = pk.waypoints[-1]
    pc = pl.plan_place(tuple(dst_xy), h.q, h.xyz, h.yaw)
    if not pc.ok:
        return {"ok": False, "why": "place: " + pc.reason}
    ws = [w for w in pk.waypoints + pc.waypoints if w.q is not None and np.abs(w.q).max() > 1e-6]
    margin = min(float(K.limit_margin_deg(w.q).min()) for w in ws)
    return {"ok": True, "pick_yaw": round(math.degrees(pk.yaw)), "place_yaw": round(math.degrees(pc.yaw)),
            "pick_route": pk.route, "place_route": pc.route,
            "clear_mm": round(min(pk.min_clear_mm, pc.min_clear_mm), 1), "margin_deg": round(margin, 1),
            "top_mm": round(max(w.xyz[2] for w in ws))}


def evaluate(layout, k: int = 10, seed: int = 0) -> dict:
    rng = random.Random(seed)
    nominal = plan(robot_xy(layout.src), robot_xy(layout.dst), [robot_xy(n) for n in layout.neighbors])
    alone = plan(robot_xy(layout.src), robot_xy(layout.dst), []) if layout.neighbors else nominal
    ok = 0
    worst_clear, worst_margin = math.inf, math.inf
    for _ in range(k):
        def j():
            r, a = PERTURB_MM * math.sqrt(rng.random()), rng.random() * 2 * math.pi
            return (r * math.cos(a), r * math.sin(a))
        res = plan(robot_xy(layout.src, j()), robot_xy(layout.dst), [robot_xy(n, j()) for n in layout.neighbors])
        if res["ok"]:
            ok += 1
            worst_clear = min(worst_clear, res["clear_mm"])
            worst_margin = min(worst_margin, res["margin_deg"])
    out = {"id": layout.id, "group": layout.group, "src": layout.src, "dst": layout.dst,
           "neighbors": " ".join(layout.neighbors), "ok": nominal["ok"], "robust": f"{ok}/{k}",
           "robust_frac": ok / k if k else float(nominal["ok"])}
    out.update({k_: v for k_, v in nominal.items() if k_ != "ok"})
    if layout.neighbors and nominal["ok"] and alone["ok"]:
        out["yaw_changed"] = (nominal["pick_yaw"] != alone["pick_yaw"]) or (nominal["place_yaw"] != alone["place_yaw"])
    if ok:
        out.update(worst_clear_mm=round(worst_clear, 1), worst_margin_deg=round(worst_margin, 1))
    return out


def _eval_star(args):
    return evaluate(*args)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--k", type=int, default=10)
    ap.add_argument("--csv", default=None)
    a = ap.parse_args()
    from multiprocessing import Pool
    from experiment import scenario as S
    layouts = list(S.MAIN + S.RANGE + S.PRACTICE)
    with Pool(min(len(layouts), 20)) as pool:
        rows = pool.map(_eval_star, [(l, a.k, i) for i, l in enumerate(layouts)])
    cols = ["id", "group", "src", "dst", "neighbors", "ok", "robust", "pick_route", "place_route", "pick_yaw",
            "place_yaw", "yaw_changed", "clear_mm", "worst_clear_mm", "margin_deg", "worst_margin_deg", "top_mm", "why"]
    print("  ".join(cols))
    for r in rows:
        print("  ".join(str(r.get(c, "")) for c in cols))
    if a.csv:
        import csv
        with open(a.csv, "w", newline="", encoding="utf-8") as fh:
            w = csv.DictWriter(fh, fieldnames=cols, extrasaction="ignore")
            w.writeheader()
            w.writerows(rows)
        print(f"→ {a.csv}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
