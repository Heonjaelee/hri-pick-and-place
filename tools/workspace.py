#!/usr/bin/env python3
"""작업환경 스냅샷 — pick 직전 보드 위 물체 배치를 고정해 경로 계획기에 넘긴다.

경로 계획기(2026-10-20 설계, 사용자 요구):
    모든 말의 높이는 같다고 보고, pick 이전에 작업환경을 저장해 두고
    그걸로 경로와 그리퍼 접근 방향을 정한다.

언제
    READY(물체·목적지 정해짐) 동안 검출 프레임마다 observe() → 주먹(pick) 순간 freeze().
    pick 뒤 집은 말은 장애물에서 빼고 '들고 있는 물체'로 옮긴다 (mark_picked).

믿을 프레임만 쓴다
    - 팔이 영점 자세 (팔이 화면에 있으면 말을 가리거나 말로 잡힌다)
    - 보드 격자 맞춤 MIN_REFIT/32 이상
    한 프레임의 검출은 흔들리므로, 최근 WINDOW 프레임에서 같은 말을 추적해
    MIN_SEEN 비율 이상 보인 것만 남기고 위치는 중앙값을 쓴다.

좌표: 보드 mm (selection_bridge.Target.board_mm 와 같은 기준 — 보드 좌상단 모서리 원점).
결과: results/workspace/<id>.json
"""
from __future__ import annotations

import json
import math
import pathlib
import time
from collections import deque
from dataclasses import asdict, dataclass, field

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
OUT_DIR = ROOT / "results/workspace"

WINDOW = 15            # 최근 이만큼의 (믿을) 프레임
MIN_SEEN = 0.8         # 그중 이 비율 이상 보인 말만
MIN_FRAMES = 5         # 믿을 프레임이 이보다 적으면 스냅샷을 만들지 않는다
MIN_REFIT = 30         # 격자 맞춤 칸 수 (32 중)
MATCH_MM = 12.0        # 프레임 사이 같은 말로 보는 거리 (칸 33.6 mm 의 약 1/3)
PIECE_DIAMETER_MM = 22.0   # 충돌 검사용 공칭 지름 (실측 약 22 mm. 검출 지름은 작게 나와 쓰지 않는다)


@dataclass
class Piece:
    board_mm: tuple[float, float]
    square: str | None = None
    seen: float = 1.0              # 최근 프레임 중 보인 비율
    spread_mm: float = 0.0         # 프레임 사이 위치 흔들림 (중앙값에서의 최대 거리)

    def to_dict(self) -> dict:
        return {"board_mm": [round(v, 1) for v in self.board_mm], "square": self.square,
                "seen": round(self.seen, 2), "spread_mm": round(self.spread_mm, 1)}


@dataclass
class Snapshot:
    snapshot_id: str
    created: str
    board_mm: float
    piece_height_mm: float
    piece_diameter_mm: float
    pieces: list[Piece]                         # 장애물 (들고 있는 말 제외)
    source_mm: tuple[float, float] | None = None
    destination_mm: tuple[float, float] | None = None
    held: Piece | None = None
    frames: int = 0                             # 쓴 프레임 수
    arm_check: str = "zero"                     # zero | unknown (팔 위치를 모른 채 찍은 프레임 포함)
    notes: list[str] = field(default_factory=list)

    def obstacles(self) -> list[Piece]:
        return list(self.pieces)

    def mark_picked(self, source_mm=None) -> Piece | None:
        """집은 말을 장애물에서 빼 held 로 옮긴다. 출발점에서 가장 가까운 말 (MATCH_MM×2 이내).
        이미 옮겼으면 그대로 둔다 (뷰어와 실행기가 같은 스냅샷을 나눠 쓴다)."""
        if self.held is not None:
            return self.held
        src = source_mm if source_mm is not None else self.source_mm
        if src is None or not self.pieces:
            return None
        d = [math.dist(p.board_mm, src) for p in self.pieces]
        i = int(np.argmin(d))
        if d[i] > 2 * MATCH_MM:
            self.notes.append(f"집은 말을 스냅샷에서 못 찾음 (가장 가까운 말 {d[i]:.1f} mm)")
            return None
        self.held = self.pieces.pop(i)
        return self.held

    def to_dict(self) -> dict:
        d = asdict(self)
        d["pieces"] = [p.to_dict() for p in self.pieces]
        d["held"] = self.held.to_dict() if self.held else None
        for k in ("source_mm", "destination_mm"):
            if d[k] is not None:
                d[k] = [round(v, 1) for v in d[k]]
        return d

    @classmethod
    def from_dict(cls, d: dict) -> "Snapshot":
        def piece(p):
            return Piece(tuple(p["board_mm"]), p.get("square"), p.get("seen", 1.0),
                         p.get("spread_mm", 0.0))
        d = dict(d)
        d["pieces"] = [piece(p) for p in d["pieces"]]
        d["held"] = piece(d["held"]) if d.get("held") else None
        for k in ("source_mm", "destination_mm"):
            if d.get(k) is not None:
                d[k] = tuple(d[k])
        return cls(**d)

    def save(self, out_dir: pathlib.Path = OUT_DIR) -> pathlib.Path:
        out_dir.mkdir(parents=True, exist_ok=True)
        path = out_dir / f"{self.snapshot_id}.json"
        path.write_text(json.dumps(self.to_dict(), ensure_ascii=False, indent=1), encoding="utf-8")
        return path

    @classmethod
    def load(cls, path) -> "Snapshot":
        return cls.from_dict(json.loads(pathlib.Path(path).read_text(encoding="utf-8")))


def pieces_board_mm(centers_px, quad, board_mm: float) -> list[tuple[float, float]]:
    """영상 좌표(말 바닥 중심) → 보드 mm. selection_bridge.resolve 와 같은 변환."""
    import cv2
    from perception.pipeline.board_geometry import homographies
    if quad is None or not len(centers_px):
        return []
    image_to_board, _ = homographies(np.float32(quad))
    b = cv2.perspectiveTransform(np.float32(centers_px).reshape(-1, 1, 2), image_to_board)
    return [(float(x) * board_mm / 8, float(y) * board_mm / 8) for x, y in b.reshape(-1, 2)]


def square_of(board_xy, board_mm: float) -> str | None:
    """보드 mm → 칸 이름 (color_pieces 와 같은 규약: 열 a~h, 행 1~8)."""
    cell = board_mm / 8
    col, row = int(board_xy[0] // cell), int(board_xy[1] // cell)
    if not (0 <= col < 8 and 0 <= row < 8):
        return None
    return f"{'abcdefgh'[col]}{row + 1}"


class WorkspaceRecorder:
    """검출 프레임을 모아 스냅샷을 만든다. 뷰어 메인 스레드에서만 부른다."""

    def __init__(self, board_mm: float, piece_height_mm: float,
                 piece_diameter_mm: float = PIECE_DIAMETER_MM, window: int = WINDOW,
                 min_seen: float = MIN_SEEN, min_refit: int = MIN_REFIT,
                 min_frames: int = MIN_FRAMES, match_mm: float = MATCH_MM) -> None:
        self.board_mm = board_mm
        self.piece_height_mm = piece_height_mm
        self.piece_diameter_mm = piece_diameter_mm
        self.min_seen, self.min_refit = min_seen, min_refit
        self.min_frames, self.match_mm = min_frames, match_mm
        self.frames: deque = deque(maxlen=window)    # 프레임마다 [(x, y), ...]
        self.arm_unknown: deque = deque(maxlen=window)
        self.rejected = {"arm": 0, "refit": 0}

    def reset(self) -> None:
        self.frames.clear()
        self.arm_unknown.clear()
        self.rejected = {"arm": 0, "refit": 0}

    def observe(self, pieces_mm, refit_used: int, arm_at_zero: bool | None) -> bool:
        """한 검출 프레임. arm_at_zero: True / False / None(모름). 쓰였으면 True."""
        if arm_at_zero is False:
            self.rejected["arm"] += 1
            return False
        if refit_used < self.min_refit:
            self.rejected["refit"] += 1
            return False
        self.frames.append([tuple(map(float, p)) for p in pieces_mm])
        self.arm_unknown.append(arm_at_zero is None)
        return True

    def _tracks(self) -> list[list[tuple[float, float]]]:
        """프레임을 순서대로 보며 가까운 말끼리 묶는다 (탐욕적 최근접 짝짓기)."""
        tracks: list[list[tuple[float, float]]] = []
        for frame in self.frames:
            centers = [np.median(np.array(t), axis=0) for t in tracks]
            free = set(range(len(tracks)))
            pairs = sorted((math.dist(p, c), i, j) for j, p in enumerate(frame)
                           for i, c in enumerate(centers))
            used = set()
            for d, i, j in pairs:
                if d > self.match_mm or i not in free or j in used:
                    continue
                tracks[i].append(frame[j])
                free.discard(i)
                used.add(j)
            tracks += [[p] for j, p in enumerate(frame) if j not in used]
        return tracks

    def build(self, source_mm=None, destination_mm=None) -> tuple[Snapshot | None, str]:
        """지금까지 모은 프레임으로 스냅샷. (스냅샷, 사유) — 못 만들면 스냅샷은 None."""
        n = len(self.frames)
        if n < self.min_frames:
            return None, (f"믿을 프레임 {n}개 < {self.min_frames} "
                          f"(팔 때문에 버림 {self.rejected['arm']}, 격자 {self.rejected['refit']})")
        pieces = []
        for t in self._tracks():
            seen = len(t) / n
            if seen < self.min_seen:
                continue
            arr = np.array(t)
            med = tuple(map(float, np.median(arr, axis=0)))
            spread = float(np.max(np.linalg.norm(arr - med, axis=1)))
            pieces.append(Piece(med, square_of(med, self.board_mm), seen, spread))
        pieces.sort(key=lambda p: (p.board_mm[1], p.board_mm[0]))
        snap = Snapshot(
            snapshot_id=time.strftime("ws_%Y%m%d_%H%M%S"),
            created=time.strftime("%Y-%m-%d %H:%M:%S"),
            board_mm=self.board_mm, piece_height_mm=self.piece_height_mm,
            piece_diameter_mm=self.piece_diameter_mm, pieces=pieces,
            source_mm=None if source_mm is None else tuple(map(float, source_mm)),
            destination_mm=None if destination_mm is None else tuple(map(float, destination_mm)),
            frames=n, arm_check="unknown" if any(self.arm_unknown) else "zero")
        if source_mm is not None and not any(math.dist(p.board_mm, source_mm) <= 2 * self.match_mm
                                             for p in pieces):
            snap.notes.append("선택한 물체가 스냅샷에 없다 (검출이 흔들렸을 수 있음)")
        return snap, f"말 {len(pieces)}개, 프레임 {n}개"


def main() -> int:
    import argparse
    ap = argparse.ArgumentParser(description="저장된 작업환경 스냅샷 보기")
    ap.add_argument("path", nargs="?", help="results/workspace/<id>.json (없으면 가장 최근)")
    args = ap.parse_args()
    path = pathlib.Path(args.path) if args.path else max(OUT_DIR.glob("*.json"), default=None,
                                                         key=lambda p: p.stat().st_mtime)
    if path is None:
        print("스냅샷 없음")
        return 1
    s = Snapshot.load(path)
    print(f"{path.name}  {s.created}  프레임 {s.frames}  팔 {s.arm_check}  말 높이 {s.piece_height_mm} mm")
    print(f"  출발 {s.source_mm}  목적지 {s.destination_mm}  들고 있음 {s.held.square if s.held else '-'}")
    for p in s.pieces:
        print(f"  {p.square or '?':>3}  ({p.board_mm[0]:6.1f}, {p.board_mm[1]:6.1f}) mm  "
              f"보임 {p.seen:.0%}  흔들림 {p.spread_mm:.1f} mm")
    for n in s.notes:
        print(f"  ※ {n}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
