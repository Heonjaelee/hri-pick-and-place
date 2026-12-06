#!/usr/bin/env python3
"""채점 — 원시 기록에서 평가 지표를 계산한다 (2026-11-10).

입력 (모두 PC 시각으로 맞춘다):
    results/experiment/<세션>/trials.jsonl, meta.json   진행 화면 (시도 시각, 전후 사진 분석)
    results/experiment/joints_*.jsonl                   관절 기록기 (두 시스템 공통)
    results/interaction_log.jsonl                       우리 시스템 상태·선택·제스처·로봇 단계
    baseline/logs/baseline_packets_*.jsonl              텔레옵 컨트롤러 입력 (헤드셋 시계 → meta 의 시계 차로 보정)
판정 기준은 인자로 받는다 (기록은 원시값, 판정은 여기서만):
    --neighbor-mm 3  --time-limit 180  --near 0.10 (관절 범위 대비)
결과: <세션>/score_trials.csv, 화면에 요약.

    python -m experiment.score results/experiment/20261112_P1_shared [다른 세션 ...]
"""
from __future__ import annotations

import argparse
import csv
import glob
import json
import math
import pathlib
import sys

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

import kinematics as K                      # noqa: E402
from experiment import scenario             # noqa: E402

DRIVER_TO_RAD = (math.pi / 180.0) / 0.017444   # 드라이버 피드백은 deg×0.017444 → 실제 rad 로
RANGE = K.Q_MAX - K.Q_MIN


def jsonl(path):
    out = []
    for line in open(path, encoding="utf-8", errors="ignore"):
        try:
            out.append(json.loads(line))
        except ValueError:
            pass
    return out


_JOINTS: np.ndarray | None = None


def _all_joints() -> np.ndarray:
    """관절 기록 전부를 한 번만 읽는다 (11-19: 시도마다 1.3 GB 를 다시 읽어 136 시도에 15 분을 넘겼다)."""
    global _JOINTS
    if _JOINTS is None:
        rows = []
        for f in sorted(glob.glob(str(ROOT / "results/experiment/joints_*.jsonl"))):
            for line in open(f, encoding="utf-8", errors="ignore"):
                if '"k": "q"' not in line:
                    continue
                try:
                    r = json.loads(line)
                except ValueError:
                    continue
                if len(r["pos"]) >= 6:
                    rows.append([r["t"]] + [v * DRIVER_TO_RAD for v in r["pos"][:6]])
        A = np.array(rows) if rows else np.zeros((0, 7))
        _JOINTS = A[np.argsort(A[:, 0], kind="stable")]
    return _JOINTS


def load_joints(t0: float, t1: float) -> np.ndarray:
    """[t0, t1] 의 관절 (N, 7): 시각 + 실제 rad 6개."""
    J = _all_joints()
    i, j = int(np.searchsorted(J[:, 0], t0, side="left")), int(np.searchsorted(J[:, 0], t1, side="right"))
    return J[i:j]


WORK_RADIUS_MM = 180.0      # 이 반경 안(베이스 쪽)은 작업 영역 밖. 텔레옵 서버 하한 182 mm 와 같은 뜻


def joint_metrics(J: np.ndarray, near: float) -> dict:
    """그리퍼가 작업 영역(반경 WORK_RADIUS_MM 이상)에 처음 들어간 때부터 마지막으로 나간 때까지의 관절 지표.
    영점 자세는 관절 2·3 한계 위라 출발·복귀 구간과 영점에서 쉬는 시간은 늘 한계에 붙는다 — 두 시스템 공통이라 뺀다.
    (2026-11-10 예비 시험: 끝을 시도 끝으로 두니 영점에서 쉰 시간이 들어가 한계 근접 56% 로 나왔다.)"""
    if len(J) < 2:
        return {}
    r = np.array([math.hypot(*K.fk(row[1:])[:2, 3]) for row in J])
    inside = np.where(r >= WORK_RADIUS_MM)[0]
    if not len(inside):
        return {}
    J = J[inside[0]:inside[-1] + 1]
    t, q = J[:, 0], J[:, 1:]
    m = np.minimum(q - K.Q_MIN, K.Q_MAX - q) / RANGE            # 0 = 한계, 0.5 = 중앙
    mmin = m.min(axis=1)
    dt = np.diff(t, append=t[-1])
    speed = np.r_[np.max(np.abs(np.degrees(np.diff(q, axis=0))) / np.maximum(np.diff(t), 1e-3)[:, None], axis=1), 0]
    at_limit = mmin < 0.5 / np.degrees(RANGE).max()           # 약 0.5° 안 = 한계에 닿음
    hits = int(np.sum(at_limit[1:] & ~at_limit[:-1]) + at_limit[0])
    j = int(np.unravel_index(np.argmin(m), m.shape)[1])
    return {"joint_window_s": round(float(t[-1] - t[0]), 2),
            "near_limit_frac": round(float(np.sum(dt[mmin < near]) / max(t[-1] - t[0], 1e-6)), 3),
            "min_norm_margin": round(float(mmin.min()), 4),
            "min_margin_deg": round(float(np.degrees((m * RANGE).min())), 2),
            "min_margin_joint": j + 1, "limit_hits": hits,
            "robot_moving_s": round(float(np.sum(dt[speed > 1.0])), 2)}


def nearest(pieces, square):
    cx, cy = scenario.cell_center_mm(square)
    best = min(pieces or [], key=lambda p: (p["board_mm"][0] - cx) ** 2 + (p["board_mm"][1] - cy) ** 2, default=None)
    return best, (None if best is None else math.hypot(best["board_mm"][0] - cx, best["board_mm"][1] - cy))


def placement(rec: dict) -> dict:
    t = rec["trial"]
    out = {}
    after = rec.get("after") or {}
    if not after.get("ok"):
        return out
    p, d = nearest(after["pieces"], t["dst"])
    if p is not None:
        out.update(place_err_mm=round(d, 2), place_square=p["square"], placed_est_height_mm=p["est_height_mm"],
                   placed_area_cells=p["area_cells"], placed_bbox_px=p["bbox_px"])
    before = rec.get("before") or {}
    moves = []
    for n in t["neighbors"]:
        a, _ = nearest(before.get("pieces"), n)
        b, _ = nearest(after["pieces"], n)
        if a and b:
            moves.append(round(math.hypot(b["board_mm"][0] - a["board_mm"][0], b["board_mm"][1] - a["board_mm"][1]), 2))
    out["neighbor_moves_mm"] = moves
    out["neighbor_max_move_mm"] = max(moves) if moves else 0.0
    out["pieces_before"] = len(before.get("pieces") or [])
    out["pieces_after"] = len(after["pieces"])
    return out


def shared_phases(rec: dict, log: list[dict]) -> dict:
    """우리 시스템: 선택·제스처·로봇 단계 (interaction_log, PC 시각)."""
    t0, t1, t = rec["t_start"], rec["t_end"], rec["trial"]
    ev = [e for e in log if t0 - 0.5 <= e.get("t", 0) <= t1 + 0.5]
    out = {}
    sel = [e for e in ev if e["event"] == "selection"]
    src = [e for e in sel if e.get("role") == "source"]
    dst = [e for e in sel if e.get("role") == "destination"]
    rej = [e for e in ev if e["event"] in ("selection_rejected", "gesture_rejected")]
    if src:
        out.update(t_select_src=round(src[0]["t"] - t0, 2), src_selected=(src[-1].get("target") or {}).get("square"),
                   src_correct=(src[-1].get("target") or {}).get("square") == t["src"])
    if dst:
        out.update(t_select_dst=round(dst[0]["t"] - t0, 2), dst_selected=(dst[-1].get("target") or {}).get("square"),
                   dst_correct=(dst[-1].get("target") or {}).get("square") == t["dst"])
    out["selections"] = len(sel)
    out["rejections"] = len(rej)
    states = {e.get("to"): e["t"] for e in ev if e["event"] == "state"}
    gest = [e for e in ev if e["event"] == "gesture"]
    raw = [e for e in ev if e["event"] == "gesture_raw"]
    for g, ready_state in (("pick", "READY"), ("place", "HOLDING")):
        acc = next((e for e in gest if e.get("gesture") == g), None)
        if acc and ready_state in states:
            out[f"{g}_gesture_latency_s"] = round(acc["t"] - states[ready_state], 2)
            out[f"{g}_gesture_attempts"] = 1 + sum(1 for r in raw if r.get("gesture") == g
                                                   and states[ready_state] <= r["t"] < acc["t"] and not r.get("fired"))
    robot = [e for e in ev if e["event"] == "robot"]
    for e in robot:
        info = e.get("info") or {}
        marks = info.get("marks") or []
        if marks:
            base = marks[0][1]
            for name, ts in marks[1:]:
                out[f"{e.get('kind')}_{name}_s"] = round(ts - base, 2)
                base = ts
        out[f"{e.get('kind')}_result"] = e.get("result")
        p = info.get("plan") or {}
        if p:
            out[f"{e.get('kind')}_plan_clear_mm"] = p.get("min_clear_mm")
            out[f"{e.get('kind')}_plan_route"] = p.get("route")
    picks = [e for e in gest if e.get("gesture") == "pick"]
    places = [e for e in gest if e.get("gesture") == "place"]
    pick_done = next((e for e in robot if e.get("kind") == "pick"), None)
    if picks and places and pick_done:
        out["human_s"] = round((picks[0]["t"] - t0) + (places[0]["t"] - pick_done["t"]), 2)
    return out


_GRIP: dict[str, list] = {}


def _grip_packets(f: str) -> list:
    """텔레옵 패킷 파일 하나의 (헤드셋 시각 s, 오른쪽 그립) — 파일마다 한 번만 읽는다."""
    if f not in _GRIP:
        _GRIP[f] = [((p.get("timestamp_ms") or 0) / 1000.0, (p.get("right") or {}).get("grip") or 0.0)
                    for p in jsonl(f)]
    return _GRIP[f]


def teleop_phases(rec: dict, offset_s: float | None) -> dict:
    """텔레옵: 데드맨(오른쪽 그립 > 0.5)을 쥔 시간. 헤드셋 시각 + offset = PC 시각."""
    if offset_s is None:
        return {"human_s_note": "시계 차 없음"}
    t0, t1 = rec["t_start"], rec["t_end"]
    pk = []
    for f in sorted(glob.glob(str(ROOT / "baseline/logs/baseline_packets_*.jsonl"))):
        if pathlib.Path(f).stat().st_mtime < t0 - 60:
            continue
        for ts_h, grip in _grip_packets(f):
            ts = ts_h + offset_s
            if t0 <= ts <= t1:
                pk.append((ts, grip))
    if len(pk) < 2:
        return {}
    pk.sort()
    t = np.array([a for a, _ in pk]); g = np.array([b for _, b in pk])
    dt = np.diff(t, append=t[-1])
    return {"human_s": round(float(np.sum(dt[g > 0.5])), 2), "packets": len(pk)}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("sessions", nargs="+")
    ap.add_argument("--neighbor-mm", type=float, default=3.0)
    ap.add_argument("--time-limit", type=float, default=180.0)
    ap.add_argument("--near", type=float, default=0.10, help="관절 범위 대비 '한계 근처' 비율")
    a = ap.parse_args()
    ilog = jsonl(ROOT / "results/interaction_log.jsonl") if (ROOT / "results/interaction_log.jsonl").exists() else []
    for s in a.sessions:
        sdir = pathlib.Path(s)
        meta = json.loads((sdir / "meta.json").read_text(encoding="utf-8"))
        offs = [c["offset_s"] for c in meta.get("clock", []) if c.get("offset_s") is not None]
        offset = float(np.median(offs)) if offs else None
        rows = []
        for rec in jsonl(sdir / "trials.jsonl"):
            t = rec["trial"]
            row = {"participant": rec["participant"], "system": rec["system"], "index": t["index"], "kind": t["kind"],
                   "layout": t["id"], "group": t["group"], "rep": t["rep"], "outcome": rec.get("outcome"),
                   "fail_code": rec.get("fail_code"), "total_s": round(rec["t_end"] - rec["t_start"], 2)}
            row.update(placement(rec))
            row.update(joint_metrics(load_joints(rec["t_start"], rec["t_end"]), a.near))
            row.update(shared_phases(rec, ilog) if rec["system"] == "shared" else teleop_phases(rec, offset))
            # 판정 (기준은 인자) — 원시값은 위에 그대로 있다
            row["success"] = bool(rec.get("outcome") == "ended" and row["total_s"] <= a.time_limit
                                  and row.get("place_square") == t["dst"]
                                  and row.get("neighbor_max_move_mm", 0.0) < a.neighbor_mm)
            rows.append(row)
        keys = sorted({k for r in rows for k in r}, key=lambda k: (k not in rows[0], k)) if rows else []
        with open(sdir / "score_trials.csv", "w", newline="", encoding="utf-8") as fh:
            w = csv.DictWriter(fh, fieldnames=keys)
            w.writeheader()
            for r in rows:
                w.writerow({k: (json.dumps(v, ensure_ascii=False) if isinstance(v, (list, dict)) else v)
                            for k, v in r.items()})
        main_rows = [r for r in rows if r["kind"] == "main"]
        print(f"{sdir.name}: 시도 {len(rows)} (본 {len(main_rows)})  시계 차 {offset}")
        if main_rows:
            sr = np.mean([r["success"] for r in main_rows])
            tt = [r["total_s"] for r in main_rows]
            nl = [r["near_limit_frac"] for r in main_rows if "near_limit_frac" in r]
            print(f"  성공률 {sr*100:.0f}%  시간 중앙 {np.median(tt):.1f} s"
                  + (f"  한계 근접 비율 중앙 {np.median(nl)*100:.0f}%" if nl else "  (관절 기록 없음)"))
        print(f"  → {sdir / 'score_trials.csv'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
