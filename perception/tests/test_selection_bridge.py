"""제스처 pick-and-place 상태 기계 (tools/selection_bridge.py) 시나리오 시험.

로봇도 헤드셋도 쓰지 않는다. 앱이 보내는 패킷을 60 Hz 로 흉내 내어 넣는다.

시나리오 (2026-09-29 확정):
    선택(물체) → 선택(목적지) → [가위: 둘 다 초기화] → 주먹: pick → 대기
    → [가위: 목적지만 초기화] → 보자기: place
"""
from __future__ import annotations

import pathlib
import sys
from types import SimpleNamespace

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

import selection_bridge as sb  # noqa: E402

# 가짜 보드: (300,100)~(812,612), 한 칸 64 px
QUAD = [(300, 100), (812, 100), (812, 612), (300, 612)]
CELL = 64


def cell_px(col: int, row: int) -> tuple[float, float]:
    return (300 + CELL * (col + 0.5), 100 + CELL * (row + 0.5))


PIECE_A = cell_px(1, 1)
PIECE_B = cell_px(5, 2)
PIECES = [PIECE_A, PIECE_B]
EMPTY_1 = cell_px(3, 4)
EMPTY_2 = cell_px(6, 6)
OFF_BOARD = (100.0, 100.0)


class Sim:
    """앱을 흉내 낸다. 60 Hz 로 패킷을 넣고, 필요할 때 update() 를 부른다."""

    def __init__(self, bridge: sb.SelectionBridge) -> None:
        self.b = bridge
        self.t = 1000.0
        self.sel_id = 0
        self.app_state = "Aiming"
        self.point = OFF_BOARD
        self.active: list[str] = []

    def _packet(self) -> None:
        r = SimpleNamespace(gaze_xy=self.point, hand_xy=self.point)
        m = SimpleNamespace(timestamp=self.t, extras={
            "state": self.app_state, "selection_id": self.sel_id, "active": list(self.active)})
        self.b.feed(r, m)
        self.t += 1 / 60

    def run(self, seconds: float) -> None:
        for _ in range(int(round(seconds * 60))):
            self._packet()

    def update(self):
        return self.b.update(QUAD, PIECES)

    DWELL = 1.0     # 앱의 dwell. 확정 좌표는 직전 window(0.6 s) 평균이라 이보다 길어야 한다

    def select(self, point):
        """조준 → dwell 확정(Aiming→LockPending) → Locked → Aiming."""
        self.point = point
        self.app_state = "Aiming"; self.run(self.DWELL)
        self.sel_id += 1
        self.app_state = "LockPending"; self.run(0.05)
        self.app_state = "Locked"; self.run(0.05)
        self.app_state = "Aiming"; self.run(0.05)
        return self.update()

    def hold(self, label, seconds):
        self.active = [label] if label else []
        self.run(seconds)
        return self.update()

    def release(self, seconds: float = 0.3):
        return self.hold(None, seconds)


@pytest.fixture
def sim():
    return Sim(sb.SelectionBridge((1280, 720), board_mm=269.0, hold_s=0.5, neutral_gap_s=0.2))


def ready(sim: Sim) -> None:
    sim.select(PIECE_A)
    sim.select(EMPTY_1)
    assert sim.b.state == sb.READY


def picked(sim: Sim) -> None:
    ready(sim)
    acts = sim.hold("Rock", 0.6)
    assert [a.kind for a in acts] == ["pick"]
    sim.release()
    sim.b.robot_finished("pick", "ok", {})
    assert sim.b.state == sb.HOLDING


# ── 정상 흐름 ──────────────────────────────────────────────────────────────

def test_happy_path(sim):
    assert sim.b.state == sb.IDLE
    assert sim.select(PIECE_A) == [] and sim.b.state == sb.SRC
    assert sim.b.source.kind == "piece"
    assert sim.select(EMPTY_1) == [] and sim.b.state == sb.READY
    assert sim.b.destination.kind == "cell"

    acts = sim.hold("Rock", 0.6)
    assert len(acts) == 1 and acts[0].kind == "pick"
    assert acts[0].source.square == sim.b.source.square
    assert sim.b.state == sb.PICKING

    sim.release()
    sim.b.robot_finished("pick", "ok", {})
    assert sim.b.state == sb.HOLDING and sim.b.destination is not None

    acts = sim.hold("Paper", 0.6)
    assert len(acts) == 1 and acts[0].kind == "place"
    assert acts[0].destination.square == sim.b.destination.square
    assert sim.b.state == sb.PLACING

    sim.release()
    sim.b.robot_finished("place", "ok", {})
    assert sim.b.state == sb.IDLE
    assert sim.b.source is None and sim.b.destination is None


def test_destination_board_mm_is_cell_center(sim):
    ready(sim)
    x, y = sim.b.destination.board_mm
    cell = 269.0 / 8
    assert x == pytest.approx(3.5 * cell) and y == pytest.approx(4.5 * cell)


# ── 오발 방지 ──────────────────────────────────────────────────────────────

def test_short_gesture_does_not_fire(sim):
    ready(sim)
    assert sim.hold("Rock", 0.3) == []
    assert sim.b.state == sb.READY


def test_fist_straight_to_palm_is_rejected(sim):
    """주먹으로 pick 한 뒤 손을 풀면 주먹→보자기로 곧장 넘어간다. 이건 place 가 아니다."""
    ready(sim)
    sim.hold("Rock", 0.6)
    sim.b.robot_finished("pick", "ok", {})          # 주먹을 쥔 채로 pick 끝남
    assert sim.b.state == sb.HOLDING
    acts = sim.hold("Paper", 0.8)                   # 풀지 않고 바로 보자기
    assert acts == [] and sim.b.state == sb.HOLDING
    # 한 번 풀었다가 다시 하면 된다
    sim.release(0.3)
    acts = sim.hold("Paper", 0.6)
    assert [a.kind for a in acts] == ["place"]


def test_gesture_held_across_state_change_is_consumed(sim):
    """PICKING 중에 보자기를 쥐고 있다가 HOLDING 이 돼도 그 보자기로는 place 하지 않는다."""
    ready(sim)
    sim.hold("Rock", 0.6)
    sim.release(0.3)
    sim.hold("Paper", 0.6)                          # 로봇이 집는 중 — 무시돼야 한다
    assert sim.b.state == sb.PICKING
    sim.b.robot_finished("pick", "ok", {})
    assert sim.hold("Paper", 1.0) == []             # 계속 쥐고 있어도 안 나간다
    sim.release(0.3)
    assert [a.kind for a in sim.hold("Paper", 0.6)] == ["place"]


def test_two_gestures_at_once_are_ignored(sim):
    ready(sim)
    sim.active = ["Rock", "Paper"]
    sim.run(1.0)
    assert sim.update() == [] and sim.b.state == sb.READY


def test_gap_can_be_disabled():
    s = Sim(sb.SelectionBridge((1280, 720), board_mm=269.0, hold_s=0.5, neutral_gap_s=0.0))
    ready(s)
    s.hold("Rock", 0.6)
    s.b.robot_finished("pick", "ok", {})            # 주먹을 쥔 채로 pick 끝남
    assert [a.kind for a in s.hold("Paper", 0.6)] == ["place"]   # 곧장 보자기 — 검사를 껐으니 받는다


# ── 초기화 (가위) ─────────────────────────────────────────────────────────

def test_reset_in_ready_clears_both(sim):
    ready(sim)
    assert sim.hold("Scissors", 0.6) == []
    assert sim.b.state == sb.IDLE
    assert sim.b.source is None and sim.b.destination is None


def test_reset_in_src_clears_source(sim):
    sim.select(PIECE_A)
    sim.hold("Scissors", 0.6)
    assert sim.b.state == sb.IDLE and sim.b.source is None


def test_reset_in_holding_clears_only_destination(sim):
    picked(sim)
    src = sim.b.source
    sim.hold("Scissors", 0.6)
    assert sim.b.state == sb.HOLDING
    assert sim.b.destination is None and sim.b.source is src
    # 목적지가 없으면 보자기는 거절
    sim.release()
    assert sim.hold("Paper", 0.6) == []
    # 목적지를 다시 고르고 place
    sim.release()
    sim.select(EMPTY_2)
    assert sim.b.destination is not None and sim.b.state == sb.HOLDING
    acts = sim.hold("Paper", 0.6)
    assert [a.kind for a in acts] == ["place"]
    assert acts[0].destination.square == sim.b.destination.square


def test_holding_can_put_back_on_source_square(sim):
    """든 채로 목적지를 초기화하면, 비어 있는 원래 칸을 목적지로 골라 되돌릴 수 있다."""
    picked(sim)
    sim.hold("Scissors", 0.6)
    sim.release()
    # 말은 이미 들렸으므로 원래 칸에는 검출되는 물체가 없다
    sim.b.update(QUAD, [PIECE_B])
    sim.point = PIECE_A
    sim.app_state = "Aiming"; sim.run(Sim.DWELL)
    sim.sel_id += 1
    sim.app_state = "LockPending"; sim.run(0.05)
    sim.app_state = "Aiming"; sim.run(0.05)
    sim.b.update(QUAD, [PIECE_B])
    assert sim.b.destination is not None
    assert sim.b.destination.square == sim.b.source.square


# ── 잘못된 입력 ───────────────────────────────────────────────────────────

def test_selection_rejections(sim):
    sim.select(EMPTY_1)                              # 물체가 아닌 칸을 출발로
    assert sim.b.state == sb.IDLE
    sim.select(OFF_BOARD)
    assert sim.b.state == sb.IDLE
    sim.select(PIECE_A)
    sim.select(PIECE_B)                              # 목적지에 물체
    assert sim.b.state == sb.SRC
    sim.select(PIECE_A)                              # 같은 칸 (물체라서 먼저 거절됨)
    assert sim.b.state == sb.SRC


def test_gestures_in_wrong_state(sim):
    assert sim.hold("Rock", 0.6) == []               # IDLE 에서 pick
    sim.release()
    sim.select(PIECE_A)
    assert sim.hold("Rock", 0.6) == []               # 목적지 없이 pick
    sim.release()
    sim.select(EMPTY_1)
    assert sim.hold("Paper", 0.6) == []              # 안 들었는데 place
    assert sim.b.state == sb.READY


def test_selection_after_ready_is_ignored(sim):
    ready(sim)
    dst = sim.b.destination
    sim.select(EMPTY_2)
    assert sim.b.destination is dst and sim.b.state == sb.READY


def test_unreachable_is_rejected():
    s = Sim(sb.SelectionBridge((1280, 720), board_mm=269.0,
                               reachable=lambda bm: bm[1] < 3 * 269.0 / 8))  # 위 3줄만
    s.select(PIECE_B)                                # row 2 — 가능
    assert s.b.state == sb.SRC
    s.select(EMPTY_1)                                # row 4 — 불가
    assert s.b.state == sb.SRC and s.b.destination is None


# ── 로봇 동작 중 / 실패 / 정지 ────────────────────────────────────────────

def test_inputs_ignored_while_busy(sim):
    ready(sim)
    sim.hold("Rock", 0.6)
    assert sim.b.state == sb.PICKING
    sim.release()
    assert sim.hold("Scissors", 0.6) == []           # 동작 중 가위 — 정지 아님, 무시
    assert sim.b.state == sb.PICKING
    sim.release()
    sim.select(EMPTY_2)
    assert sim.b.state == sb.PICKING


def test_pick_failure_returns_to_idle(sim):
    ready(sim)
    sim.hold("Rock", 0.6)
    sim.b.robot_finished("pick", "fail", {"error": "빈손"})
    assert sim.b.state == sb.IDLE
    assert sim.b.source is None and sim.b.destination is None


def test_stop_and_recover_while_holding(sim):
    picked(sim)
    sim.hold("Paper", 0.6)
    assert sim.b.state == sb.PLACING
    sim.b.robot_finished("place", "stopped", {})
    assert sim.b.state == sb.STOPPED
    sim.release()
    assert sim.hold("Paper", 0.6) == [] and sim.hold("Rock", 0.6) == []
    assert sim.b.begin_recover() and sim.b.state == sb.RECOVERING
    sim.b.robot_finished("recover", "ok", {"holding": True})
    assert sim.b.state == sb.HOLDING and sim.b.destination is None


def test_stop_and_recover_empty(sim):
    ready(sim)
    sim.hold("Rock", 0.6)
    sim.b.robot_finished("pick", "stopped", {})
    assert sim.b.begin_recover()
    sim.b.robot_finished("recover", "ok", {"holding": False})
    assert sim.b.state == sb.IDLE and sim.b.source is None


def test_recover_only_from_stopped(sim):
    ready(sim)
    assert not sim.b.begin_recover()


def test_pc_reset_matches_scissors(sim):
    ready(sim)
    sim.b.reset()
    assert sim.b.state == sb.IDLE


# ── 기록 ──────────────────────────────────────────────────────────────────

def test_events_logged_with_separate_gaze_and_hand(sim):
    sim.point = PIECE_A
    sim.select(PIECE_A)
    evs = sim.b.drain_events()
    sel = [e for e in evs if e["event"] == "selection"]
    assert sel and sel[0]["gaze"] is not None and sel[0]["hand"] is not None
    assert any(e["event"] == "state" and e["to"] == sb.SRC for e in evs)
    assert sim.b.drain_events() == []                # 한 번 가져가면 비워진다


# ── 실기 시험에서 나온 것 (2026-09-29) ─────────────────────────────────────

def test_scissors_made_from_fist_is_accepted(sim):
    """사람들은 주먹에서 두 손가락을 펴서 가위를 만든다. 그 주먹이 아무 일도 안 했다면
    (HOLDING 에서는 pick 이 뜻이 없다) 곧장 이어진 가위를 막으면 안 된다.
    실측: 가위 거절 14회 중 13회가 이 경우였다."""
    picked(sim)
    sim.hold("Rock", 1.0)                            # HOLDING 에서 주먹 — 거절, 아무 일 없음
    assert sim.b.state == sb.HOLDING
    sim.hold("Scissors", 0.6)                        # 풀지 않고 곧장 가위
    assert sim.b.destination is None                 # 목적지 초기화가 됐다


def test_scissors_after_accepted_gesture_still_needs_release(sim):
    """수행된 제스처(pick) 다음에는 여전히 손을 풀어야 한다."""
    ready(sim)
    sim.hold("Rock", 0.6)                            # pick 수행
    sim.b.robot_finished("pick", "ok", {})
    sim.hold("Scissors", 0.6)                        # 풀지 않고 곧장
    assert sim.b.destination is not None             # 막혔다
    sim.release(0.3)
    sim.hold("Scissors", 0.6)
    assert sim.b.destination is None                 # 풀었다가 하면 된다


def test_events_are_processed_in_time_order(sim):
    """목적지를 확정하기 직전에 낸 주먹은 SRC 상태의 주먹이다 — pick 이 되면 안 된다.
    선택을 먼저 몰아서 처리하면 이 주먹이 READY 에서 판정돼 pick 이 나간다."""
    sim.select(PIECE_A)
    assert sim.b.state == sb.SRC
    sim.active = ["Rock"]                            # 주먹을 쥔 채로
    sim.point = EMPTY_1
    sim.app_state = "Aiming"; sim.run(Sim.DWELL)     # 주먹이 0.5 s 에 먼저 발동 (SRC)
    sim.sel_id += 1
    sim.app_state = "LockPending"; sim.run(0.05)     # 그 뒤에 목적지 확정
    acts = sim.update()                              # 둘을 한 번에 처리
    assert acts == []
    assert sim.b.state == sb.READY


def test_wrong_state_message_takes_priority_over_release(sim):
    """IDLE 에서 주먹은 어차피 안 된다. '손을 풀었다가' 가 아니라 그 이유를 알려야 한다."""
    ready(sim)
    sim.hold("Scissors", 0.6)                        # 초기화 수행 → IDLE, 손풀기 필요
    assert sim.b.state == sb.IDLE
    sim.hold("Rock", 0.6)                            # 풀지 않고 곧장 주먹
    assert "먼저" in sim.b.message and "풀었다가" not in sim.b.message
