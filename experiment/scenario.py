#!/usr/bin/env python3
"""평가 시나리오 — 배치와 참가자별 시도 순서 (2026-11-10 개정: 12 배치 × 1회).

배치는 보드 칸 이름(열 a~h, 행 1~8, color_pieces 규약)이고 말은 칸 중앙에 둔다. 모든 참가자·두 시스템이 같은 배치.
    비교 12개 = 4 종류 × 3 (종류마다 가로·세로·대각 이동, O 만 셋 다 가로)
        S 단독      이웃 없음
        N 근접      출발 또는 도착 바로 옆에 이웃 1개 — 이웃 때문에 계획기의 접근 yaw 가 실제로 바뀌는 배치만
        O 경로 장애 출발·도착 사이 칸에 이웃 1개 — 직선으로 못 가 들어 올려 넘는(raised) 배치만
        D 밀집      출발 옆 1개 + 도착 옆 1개
    범위 2개 = 출발 칸의 두 옆을 막은 L자 — 계획기가 접근 방향이 없다고 거부 (텔레옵으로 되는지 보려고, 따로 보고)
    연습 3개 = 비교와 칸 쌍이 겹치지 않는 S·N
고른 근거 (experiment/layout_eval.py, 후보 2092개 중):
    출발·도착은 교정점이 덮는 c~f열 2~4줄, 이웃은 b~g열 2~4줄. 출발→도착 칸 쌍은 O2·O3(같은 쌍, 반대 방향·다른 장애물)
    말고는 겹치지 않는다. 말을 반지름 5 mm 안에서 무작위로 옮겨 100번 계획 → 비교 배치 90 % 이상 (S 100, N 98~100, O 100,
    D 95~97), 범위 배치 0 %. 관절 한계 여유 S·N·D 10° 이상, O 4.7~6.0° (넘는 높이 226 mm — 세로 O 는 3° 라 뺐다).
한 사람·한 시스템: 연습 3 → 비교 12 (무작위) → 범위 2. 순서는 (참가자, 시스템) 으로 정해지는 난수라 다시 만들어도 같다.
2회 반복을 하지 않는 이유: 예비 시험(11-10) 기준 참가자당 3시간 이상 → HMD 피로가 섞이고 수행 시간이 긴 텔레옵에 불리.

    python -m experiment.scenario --check          # 지금 교정·계획기로 각 배치 확인 (로봇 없음)
    python -m experiment.scenario --order P1 shared
    python -m experiment.layout_eval --k 100       # 견고성 표 (보고서용)
"""
from __future__ import annotations

import argparse
import hashlib
import random
from dataclasses import asdict, dataclass

BOARD_MM = 269.0
CELL = BOARD_MM / 8


@dataclass(frozen=True)
class Layout:
    id: str
    group: str            # S | N | O | D | R(범위) | P(연습)
    src: str
    dst: str
    neighbors: tuple[str, ...] = ()
    note: str = ""


MAIN = (
    Layout("S1", "S", "c4", "e4", (), "가로"), Layout("S2", "S", "f4", "f2", (), "세로"),
    Layout("S3", "S", "e3", "c2", (), "대각"),
    Layout("N1", "N", "d3", "f3", ("c3",), "가로, 출발 옆"), Layout("N2", "N", "d4", "d2", ("e2",), "세로, 도착 옆"),
    Layout("N3", "N", "c3", "e2", ("f2",), "대각, 도착 옆"),
    Layout("O1", "O", "f2", "c2", ("d2",), "가로 2줄, 사이에 이웃"), Layout("O2", "O", "c3", "f3", ("e3",), "가로 3줄, 사이에 이웃"),
    Layout("O3", "O", "f3", "c3", ("d3",), "가로 3줄 반대, 사이에 이웃"),
    Layout("D1", "D", "f4", "d4", ("c4", "g4"), "가로, 출발·도착 옆"), Layout("D2", "D", "e2", "e4", ("d2", "f4"), "세로, 출발·도착 옆"),
    Layout("D3", "D", "c3", "e4", ("b3", "f4"), "대각, 출발·도착 옆"),
)
RANGE = (
    Layout("R1", "R", "c3", "f2", ("b3", "c4"), "출발 왼쪽·앞 막힘 — 계획기 거부 예상"),
    Layout("R2", "R", "c2", "f3", ("b2", "c3"), "출발 왼쪽·앞 막힘 — 계획기 거부 예상"),
)
PRACTICE = (
    Layout("P1", "P", "c2", "e3"), Layout("P2", "P", "e2", "c2", ("b2",)), Layout("P3", "P", "f3", "d4"),
)
ALL = {l.id: l for l in MAIN + RANGE + PRACTICE}


def cell_center_mm(square: str) -> tuple[float, float]:
    """칸 이름 → 보드 mm (칸 중앙). 보드 좌상단 모서리 원점, color_pieces 와 같은 규약."""
    c, r = "abcdefgh".index(square[0]), int(square[1]) - 1
    return ((c + 0.5) * CELL, (r + 0.5) * CELL)


def order(participant: str, system: str) -> list[dict]:
    """한 사람·한 시스템의 시도 목록 (재현 가능)."""
    seed = int(hashlib.sha256(f"{participant}|{system}".encode()).hexdigest()[:8], 16)
    rng = random.Random(seed)
    out = [dict(kind="practice", rep=1, **asdict(l)) for l in PRACTICE]
    block = list(MAIN)
    rng.shuffle(block)
    out += [dict(kind="main", rep=1, **asdict(l)) for l in block]
    out += [dict(kind="range", rep=1, **asdict(l)) for l in RANGE]
    for i, t in enumerate(out, 1):
        t["index"] = i
        t["neighbors"] = list(t["neighbors"])
    return out


def check() -> int:
    """지금 교정·계획기로 각 배치를 계획해 본다 (로봇 없음)."""
    import math
    import pathlib
    import sys
    import numpy as np
    root = pathlib.Path(__file__).resolve().parent.parent
    sys.path.insert(0, str(root / "tools"))
    import planner as P
    from robot_exec import BoardToRobot
    from place_calib import load_plane
    tf = BoardToRobot.load()
    gz = (load_plane() + 0.032) * 1000.0
    g = P.PIECE_H - (gz - P.FINGERTIP - P.BOARD_Z)
    rob = lambda sq: np.array(tf.robot_mm(cell_center_mm(sq)))
    bad = 0
    for l in MAIN + RANGE + PRACTICE:
        pl = P.Planner([rob(n) for n in l.neighbors], gz, g)
        pk = pl.plan_pick(rob(l.src), np.zeros(6), None, None)
        res = pk.reason if not pk.ok else None
        if pk.ok:
            h = pk.waypoints[-1]
            pc = pl.plan_place(rob(l.dst), h.q, h.xyz, h.yaw)
            res = None if pc.ok else pc.reason
        expect_refuse = l.group == "R"
        ok = (res is None) != expect_refuse
        bad += not ok
        print(f"  {l.id:3s} {l.src}→{l.dst} 이웃{list(l.neighbors)}: "
              f"{'계획 가능' if res is None else '거부 — ' + res}{'' if ok else '   ★ 예상과 다름'}")
    return 1 if bad else 0


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--order", nargs=2, metavar=("PARTICIPANT", "SYSTEM"))
    a = ap.parse_args()
    if a.check:
        return check()
    if a.order:
        for t in order(*a.order):
            print(f"{t['index']:2d} {t['kind']:8s} 회{t['rep']} {t['id']:3s} {t['src']}→{t['dst']} 이웃 {t['neighbors']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
