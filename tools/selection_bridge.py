"""
헤드셋 입력을 pick-and-place 상태 기계로 바꾼다.

앱(Hri_Quest, 2026-09-08 빌드, "tracking" 형식):
    선택   — 시선과 손 포인터를 목표에 맞추고 머무르면(dwell) Aiming → LockPending.
             확정 시점의 좌표는 이미 흔들린 경우가 있어 직전 window 초의 평균을 쓴다.
    제스처 — active_labels 에 Rock(주먹) / Paper(보자기) / Scissors(가위).
             명령 대응은 앱이 정하지 않으므로 여기서 정한다.

좌표계: 앱은 왜곡 보정 영상 기준 UV(0~1, 좌상단 원점)를 보낸다. 실기 확인 완료.

시나리오 (2026-09-29 확정)
    선택(물체) → 선택(목적지) → [가위: 둘 다 초기화]
    → 주먹: pick → 대기(물체 xy 위에서 든 채)
    → [가위: 목적지만 초기화 → 목적지 다시 선택]
    → 보자기: place

상태
    IDLE        아무것도 선택 안 됨                        선택 → 물체면 SRC
    SRC         물체만 선택됨                              선택 → 빈 칸이면 READY,  가위 → IDLE
    READY       물체+목적지 선택됨                         주먹 → PICKING,  가위 → IDLE (둘 다 초기화)
    PICKING     로봇이 집는 중        (입력 무시, 정지는 PC 키보드 x)
    HOLDING     물체 xy 위에서 든 채 대기
                  목적지 있음                              보자기 → PLACING, 가위 → 목적지만 초기화
                  목적지 없음                              선택 → 빈 칸이면 목적지 지정
    PLACING     로봇이 놓는 중        (입력 무시)
    STOPPED     키보드 x 로 정지됨. PC 에서 h 로 복구
    RECOVERING  복구 중               (입력 무시)

제스처 오발 방지 (둘 다 설정값)
    hold_s          이 시간 이상 유지해야 인정한다.
    neutral_gap_s   **수행된** 제스처 다음에는 이 시간 이상 손을 풀어야(제스처 없음) 다음을 받는다.
                    주먹으로 pick 한 뒤 손을 풀면 주먹→보자기로 곧장 넘어가며 place 가
                    오발할 수 있다. 보자기는 편하게 편 손과 같은 모양이라 특히 위험하다.
                    거절돼 아무 일도 안 한 제스처 다음에는 풀 필요가 없다 — 사람들은 가위를
                    주먹에서 두 손가락을 펴서 만드는데, 처음 규칙(제스처→제스처면 무조건 거절)은
                    그 가위를 막았다 (2026-09-29 실측: 가위 거절 14회 중 13회가 주먹 직후).
    상태가 바뀌면, 그 순간 쥐고 있던 제스처는 소진된다 — 한 번 풀었다가 다시 해야 한다.
    선택과 제스처는 들어온 시각 순서대로 처리한다.
"""
from __future__ import annotations

import threading
import time
from collections import deque
from dataclasses import dataclass, field

import cv2
import numpy as np

# 상태
IDLE, SRC, READY = "IDLE", "SRC", "READY"
PICKING, HOLDING, PLACING = "PICKING", "HOLDING", "PLACING"
STOPPED, RECOVERING = "STOPPED", "RECOVERING"
BUSY = {PICKING, PLACING, RECOVERING}

# 앱 제스처 이름 → 기능
DEFAULT_GESTURES = {"Rock": "pick", "Paper": "place", "Scissors": "reset"}
GESTURE_KO = {"pick": "주먹(pick)", "place": "보자기(place)", "reset": "가위(초기화)"}


@dataclass
class Target:
    kind: str                      # "piece" | "cell"
    square: str | None
    point_px: tuple[float, float]
    board_mm: tuple[float, float]
    piece_index: int | None = None
    distance_px: float | None = None

    def to_dict(self) -> dict:
        return {"kind": self.kind, "square": self.square,
                "image_xy": [round(v, 1) for v in self.point_px],
                "board_mm": [round(v, 1) for v in self.board_mm],
                "piece_index": self.piece_index}


@dataclass
class Action:
    """로봇에게 내릴 동작. 뷰어가 받아 Executor 에 넘긴다."""
    kind: str                      # "pick" | "place"
    action_id: int
    source: Target | None
    destination: Target | None
    created_at: float = field(default_factory=time.time)

    @property
    def tag(self) -> str:
        s = self.source.square if self.source else "?"
        d = self.destination.square if self.destination else "?"
        return f"#{self.action_id} {s}→{d}"


class SelectionBridge:
    """패킷 → (선택·제스처) → 상태 기계 → 로봇 동작.

    feed() 는 입력 서버 스레드에서, update()·robot_finished()·reset() 은 뷰어 메인
    스레드에서 불린다. 하나의 잠금으로 둘을 직렬화한다.
    """

    def __init__(self, image_size: tuple[int, int], board_mm: float = 280.0,
                 window_s: float = 0.6, piece_radius_cells: float = 0.6,
                 gestures: dict[str, str] | None = None,
                 hold_s: float = 0.5, neutral_gap_s: float = 0.2,
                 reachable=None) -> None:
        self.w, self.h = image_size
        self.board_mm = board_mm
        self.window_s = window_s
        self.piece_radius_cells = piece_radius_cells
        self.gestures = dict(gestures or DEFAULT_GESTURES)
        self.hold_s = hold_s
        self.neutral_gap_s = neutral_gap_s
        self.reachable = reachable          # board_mm -> bool. 없으면 검사 안 함

        self._lock = threading.Lock()
        self.history: deque = deque(maxlen=64)
        self.prev_app_state: str | None = None
        self.pending_sel: list[dict] = []   # 아직 칸/물체로 바꾸지 못한 선택
        self.pending_gest: list[dict] = []  # 인정된 제스처

        self.state = IDLE
        self.source: Target | None = None
        self.destination: Target | None = None
        self.message = "물체를 선택하세요"
        self.counter = 0
        self._events: list[dict] = []       # 기록용. 뷰어가 drain_events() 로 가져간다

        # 제스처 추적 (feed 스레드)
        self._g_cur: str | None = None      # 지금 쥐고 있는 기능 (pick/place/reset/None)
        self._g_since = 0.0                 # 그 제스처가 시작된 패킷 시각
        self._g_fired = False
        self._g_consumed = False            # 상태가 바뀌어 무효가 됐다
        self._armed = True                  # 다음 명령을 받을 준비. 수행되면 False, 손을 풀면 True
        self._none_since = -1e9             # 제스처 없음이 시작된 시각
        self.active_labels: list[str] = []  # 표시용

    # ── 입력 (입력 서버 스레드) ───────────────────────────────────────────
    def feed(self, result, message) -> None:
        ex = message.extras or {}
        now = message.timestamp
        with self._lock:
            self.history.append((now, result.gaze_xy, result.hand_xy))

            # 선택: 앱의 Aiming → LockPending 전이
            app_state = ex.get("state")
            if app_state == "LockPending" and self.prev_app_state != "LockPending":
                g, h, fused = self._recent_points(now)
                self.pending_sel.append({"sel": ex.get("selection_id"), "t": now,
                                         "point": fused, "gaze": g, "hand": h})
            self.prev_app_state = app_state

            # 제스처
            active = [str(a) for a in (ex.get("active") or [])]
            self.active_labels = active
            mapped = {self.gestures[a] for a in active if a in self.gestures}
            # 둘 이상이 동시에 켜지면 모호하다 → 아무것도 아닌 것으로 본다
            cur = next(iter(mapped)) if len(mapped) == 1 else None
            self._track_gesture(cur, now, active)

    def _track_gesture(self, cur: str | None, now: float, active: list[str]) -> None:
        if cur != self._g_cur:
            prev = self._g_cur
            # 분류기가 실제로 무엇을 얼마나 내놓았는지 — 인정 여부와 무관하게 남긴다.
            # hold_s 를 정하려면 짧게 튀는 오인식의 길이 분포가 필요하다.
            if prev is not None:
                self._log("gesture_raw", gesture=prev, held_s=round(now - self._g_since, 3),
                          fired=self._g_fired, consumed=self._g_consumed)
            if cur is None:
                self._none_since = now
            self._g_cur, self._g_since = cur, now
            self._g_fired, self._g_consumed = False, False
        # 손을 충분히 풀고 있으면 다음 명령을 받을 준비가 된다
        if cur is None and now - self._none_since >= self.neutral_gap_s:
            self._armed = True
        if cur is None or self._g_fired or self._g_consumed:
            return
        if now - self._g_since < self.hold_s:
            return
        self._g_fired = True
        self.pending_gest.append({"action": cur, "t": now, "labels": active})

    def _recent_points(self, now: float):
        """확정 직전 window 초의 시선 평균, 손 평균, 둘을 1:1 로 섞은 점."""
        gs, hs = [], []
        for t, g, h in self.history:
            if now - t > self.window_s:
                continue
            if g: gs.append(g)
            if h: hs.append(h)
        g = tuple(map(float, np.mean(gs, axis=0))) if gs else None
        h = tuple(map(float, np.mean(hs, axis=0))) if hs else None
        pts = [p for p in (g, h) if p is not None]
        fused = tuple(map(float, np.mean(pts, axis=0))) if pts else None
        return g, h, fused

    # ── 판정 ─────────────────────────────────────────────────────────────
    def resolve(self, point_px, quad, piece_centers) -> Target | None:
        """화면 좌표 → 물체 또는 칸. quad 는 보드 네 모서리(초록 격자)."""
        from perception.pipeline.board_geometry import homographies, image_point_to_square
        if quad is None or point_px is None:
            return None
        quad = np.float32(quad)
        if cv2.pointPolygonTest(quad, tuple(map(float, point_px)), False) < 0:
            return None                                   # 보드 밖
        square = image_point_to_square(np.float32(point_px), quad)
        image_to_board, _ = homographies(quad)
        cell_px = float(np.mean([np.linalg.norm(quad[1] - quad[0]),
                                 np.linalg.norm(quad[3] - quad[0])]) / 8)

        best_i, best_d = None, None
        for i, c in enumerate(piece_centers):
            d = float(np.linalg.norm(np.asarray(point_px) - np.asarray(c)))
            if best_d is None or d < best_d:
                best_i, best_d = i, d
        if best_i is not None and best_d <= cell_px * self.piece_radius_cells:
            p = np.float32(piece_centers[best_i])
            b = cv2.perspectiveTransform(p.reshape(1, 1, 2), image_to_board)[0][0]
            return Target("piece", image_point_to_square(p, quad), tuple(map(float, p)),
                          (float(b[0]) * self.board_mm / 8, float(b[1]) * self.board_mm / 8),
                          piece_index=best_i, distance_px=best_d)

        b = cv2.perspectiveTransform(np.float32(point_px).reshape(1, 1, 2), image_to_board)[0][0]
        # 칸 중앙을 목적지 좌표로 쓴다 (사람이 칸 안 어디를 봤든 중앙에 놓는다)
        col, row = int(np.floor(b[0])), int(np.floor(b[1]))
        cell = self.board_mm / 8
        return Target("cell", square, tuple(map(float, point_px)),
                      ((col + 0.5) * cell, (row + 0.5) * cell), distance_px=best_d)

    # ── 상태 전이 (메인 스레드) ──────────────────────────────────────────
    def _set_state(self, new: str, why: str) -> None:
        if new != self.state:
            self._log("state", frm=self.state, to=new, why=why)
            self.state = new
        # 이 순간 쥐고 있던 제스처는 소진 — 한 번 풀었다가 다시 해야 한다
        self._g_consumed = True

    def _say(self, msg: str) -> None:
        self.message = msg

    def _log(self, event: str, **kw) -> None:
        self._events.append({"t": time.time(), "event": event, "state": self.state, **kw})

    def drain_events(self) -> list[dict]:
        with self._lock:
            out, self._events = self._events, []
        return out

    def update(self, quad, piece_centers) -> list[Action]:
        """매 프레임 호출. 쌓인 선택·제스처를 상태 기계에 반영하고 로봇 동작을 돌려준다."""
        out: list[Action] = []
        with self._lock:
            evs = ([("sel", e) for e in self.pending_sel] +
                   [("gest", e) for e in self.pending_gest])
            self.pending_sel, self.pending_gest = [], []
            # 들어온 시각 순서대로. 선택을 먼저 몰아서 처리하면, 목적지를 고르기 직전에
            # 낸 주먹이 "목적지가 정해진 상태"로 판정돼 pick 이 나간다.
            for kind, ev in sorted(evs, key=lambda x: x[1]["t"]):
                if kind == "sel":
                    self._on_selection(ev, quad, piece_centers)
                else:
                    act = self._on_gesture(ev)
                    if act is not None:
                        out.append(act)
        return out

    def _on_selection(self, ev: dict, quad, piece_centers) -> None:
        s = self.state
        if s in BUSY or s == STOPPED:
            self._log("selection_ignored", reason="busy", sel=ev["sel"])
            return
        if s == READY or (s == HOLDING and self.destination is not None):
            self._say("이미 정해져 있다 — 바꾸려면 가위로 초기화")
            self._log("selection_ignored", reason="already_set", sel=ev["sel"])
            return

        target = self.resolve(ev["point"], quad, piece_centers)
        rec = {"sel": ev["sel"], "point": ev["point"], "gaze": ev["gaze"], "hand": ev["hand"],
               "target": target.to_dict() if target else None}
        if target is None:
            self._say(f"선택 #{ev['sel']}: 보드 밖")
            self._log("selection_rejected", reason="off_board", **rec)
            return
        if self.reachable is not None and not self.reachable(target.board_mm):
            self._say(f"{target.square}: 로봇이 닿지 않는 칸이다")
            self._log("selection_rejected", reason="unreachable", **rec)
            return

        if s == IDLE:
            if target.kind != "piece":
                self._say(f"{target.square} 에 물체가 없다 — 물체부터 고르세요")
                self._log("selection_rejected", reason="not_piece", **rec)
                return
            self.source = target
            self._set_state(SRC, "source_selected")
            self._say(f"물체 {target.square} — 이제 목적지를 고르세요")
            self._log("selection", role="source", **rec)
        elif s in (SRC, HOLDING):
            if target.kind == "piece":
                self._say(f"목적지 {target.square} 에 물체가 있다 — 빈 칸을 고르세요")
                self._log("selection_rejected", reason="occupied", **rec)
                return
            if s == SRC and self.source and target.square == self.source.square:
                self._say("출발과 같은 칸이다")
                self._log("selection_rejected", reason="same_square", **rec)
                return
            self.destination = target
            self._log("selection", role="destination", **rec)
            if s == SRC:
                self._set_state(READY, "destination_selected")
                self._say(f"{self.source.square} → {target.square} 준비 — 주먹: pick / 가위: 초기화")
            else:
                self._g_consumed = True          # 상태는 그대로지만 조건이 바뀌었다
                self._say(f"목적지 {target.square} — 보자기: place / 가위: 목적지 초기화")

    def _check(self, g: str, s: str) -> str | None:
        """이 상태에서 이 제스처가 뜻이 있는가. 없으면 그 이유를 돌려준다."""
        if g == "reset":
            if s in (SRC, READY) or (s == HOLDING and self.destination is not None):
                return None
            return ("목적지가 이미 비어 있다 — 목적지를 고르세요" if s == HOLDING
                    else "초기화할 것이 없다")
        if g == "pick":
            if s == READY:
                return None
            return {IDLE: "물체와 목적지를 먼저 고르세요",
                    SRC: "목적지를 먼저 고르세요",
                    HOLDING: "이미 들고 있다 — 보자기로 place"}.get(s, "지금은 pick 할 수 없다")
        if g == "place":
            if s != HOLDING:
                return "들고 있는 물체가 없다 — 주먹으로 먼저 pick"
            if self.destination is None:
                return "목적지를 먼저 고르세요"
            return None
        return "알 수 없는 제스처"

    def _on_gesture(self, ev: dict, from_pc: bool = False) -> Action | None:
        g, s = ev["action"], self.state
        rec = {"gesture": g, "labels": ev["labels"]}
        if s in BUSY or s == STOPPED:
            self._log("gesture_ignored", reason="busy", **rec)
            return None
        # 1) 이 상태에서 뜻이 없으면 그 이유를 먼저 알린다 (손풀기 안내보다 우선)
        why = self._check(g, s)
        if why is not None:
            self._say(why)
            self._log("gesture_rejected", reason="wrong_state", **rec)
            return None
        # 2) 직전에 수행된 제스처가 있으면 손을 한 번 풀었어야 한다
        if not from_pc and self.neutral_gap_s > 0 and not self._armed:
            self._say(f"{GESTURE_KO[g]}: 손을 한 번 풀었다가 다시 하세요")
            self._log("gesture_rejected", reason="no_neutral_gap", **rec)
            return None
        # 3) 수행
        if not from_pc:
            self._armed = False
        if g == "reset":
            if s == READY:
                self.source = self.destination = None
                self._set_state(IDLE, "reset_both")
                self._say("초기화 — 물체를 다시 고르세요")
            elif s == SRC:
                self.source = None
                self._set_state(IDLE, "reset_source")
                self._say("초기화 — 물체를 다시 고르세요")
            else:                                        # HOLDING, 목적지 있음
                self.destination = None
                self._g_consumed = True
                self._say("목적지 초기화 — 목적지를 다시 고르세요")
            self._log("gesture", **rec)
            return None
        self.counter += 1
        act = Action(g, self.counter, self.source, self.destination)
        self._set_state(PICKING if g == "pick" else PLACING, g)
        self._say(f"{g} {act.tag}")
        self._log("gesture", action_id=act.action_id, **rec)
        return act

    def robot_finished(self, kind: str, result: str, info: dict | None = None) -> None:
        """Executor 결과를 반영한다. result: ok / fail / stopped."""
        info = info or {}
        with self._lock:
            self._log("robot", kind=kind, result=result, info=info)
            if result == "stopped":
                self._set_state(STOPPED, f"{kind}_stopped")
                self._say("정지됨 — PC 에서 h 로 복구")
                return
            if kind == "pick":
                if result == "ok":
                    self._set_state(HOLDING, "picked")
                    if self.destination is not None:
                        self._say(f"들고 대기 — 보자기: {self.destination.square} 에 place / 가위: 목적지 초기화")
                    else:
                        self._say("들고 대기 — 목적지를 고르세요")
                else:
                    self.source = self.destination = None
                    self._set_state(IDLE, "pick_failed")
                    self._say(f"집기 실패 — 다시 고르세요 ({info.get('error', '')})")
            elif kind == "place" and result != "ok" and info.get("holding"):
                # 놓지 못하고 들고 올라왔다 (목적지가 막힘·계획 실패) → 다른 목적지를 고른다
                self.destination = None
                self._set_state(HOLDING, "place_failed_holding")
                self._say(f"놓기 실패 — 들고 있다. 목적지를 다시 고르세요 ({info.get('error', '')})")
            elif kind == "place":
                self.source = self.destination = None
                self._set_state(IDLE, "placed" if result == "ok" else "place_failed")
                self._say("놓기 완료 — 다음 물체를 고르세요" if result == "ok"
                          else f"놓기 실패 ({info.get('error', '')})")
            elif kind == "recover":
                if result == "ok" and info.get("holding"):
                    self.destination = None
                    self._set_state(HOLDING, "recovered_holding")
                    self._say("복구 — 들고 있다. 목적지를 고르세요")
                else:
                    self.source = self.destination = None
                    self._set_state(IDLE, "recovered")
                    self._say("복구 완료 — 물체를 고르세요")

    # ── PC 쪽 조작 ───────────────────────────────────────────────────────
    def reset(self) -> None:
        """PC 키 c. 가위와 같은 초기화 (동작 중에는 무시)."""
        with self._lock:
            self._on_gesture({"action": "reset", "t": 0.0, "labels": ["PC"]}, from_pc=True)

    def begin_recover(self) -> bool:
        """PC 키 h. STOPPED 에서만."""
        with self._lock:
            if self.state != STOPPED:
                return False
            self._set_state(RECOVERING, "pc_recover")
            self._say("복구 중")
            return True

    def mark_stopped(self) -> None:
        """로봇 실행이 꺼져 있을 때 뷰어가 직접 부른다."""
        with self._lock:
            self._set_state(STOPPED, "pc_stop")

    @property
    def hint(self) -> str:
        """화면 표시용 (영문 — OpenCV 기본 글꼴은 한글을 못 그린다)."""
        s = self.state
        if s == IDLE:
            return "select an OBJECT"
        if s == SRC:
            return "select a DESTINATION  |  SCISSORS: reset"
        if s == READY:
            return "FIST: pick  |  SCISSORS: reset all"
        if s == HOLDING:
            return ("PALM: place  |  SCISSORS: reset destination" if self.destination
                    else "select a DESTINATION")
        if s == STOPPED:
            return "STOPPED  -  press h on PC to recover"
        return s.lower() + "..."
