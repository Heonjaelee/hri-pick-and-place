from __future__ import annotations

import unittest

from perception.input.quest_adapter import (
    AdapterConfig,
    Command,
    QuestAdapter,
    RejectReason,
    SupervisorBridge,
)
from perception.input.quest_message import (
    Gesture,
    MessageError,
    QuestMessage,
    from_legacy_dict,
    from_tracking_dict,
    is_legacy_payload,
    is_tracking_payload,
    parse_gesture_map,
)
from perception.input.replay_client import DEMO_SCRIPT, script_to_messages


def packet(
    frame_id: int,
    gesture: Gesture = Gesture.NONE,
    timestamp: float = 0.0,
    gaze_uv: tuple[float, float] = (0.5, 0.25),
    hand_uv: tuple[float, float] = (0.5, 0.25),
    gaze_valid: bool = True,
    hand_valid: bool = True,
    session_id: str = "q1",
) -> QuestMessage:
    return QuestMessage(
        session_id=session_id,
        frame_id=frame_id,
        timestamp=timestamp,
        gaze_uv=gaze_uv,
        hand_uv=hand_uv,
        gaze_valid=gaze_valid,
        hand_valid=hand_valid,
        gesture=gesture,
    )


class QuestMessageTest(unittest.TestCase):
    def test_round_trips_through_json(self) -> None:
        original = packet(7, Gesture.EXECUTE, timestamp=1.5)
        self.assertEqual(QuestMessage.from_json(original.to_json()), original)

    def test_rejects_malformed_payloads(self) -> None:
        base = packet(1).to_dict()
        cases = {
            "wrong type": {**base, "type": "something_else"},
            "uv above one": {**base, "gaze_uv": [1.2, 0.4]},
            "uv below zero": {**base, "hand_uv": [0.4, -0.01]},
            "uv not a pair": {**base, "gaze_uv": [0.4]},
            "negative frame": {**base, "frame_id": -1},
            "bool frame": {**base, "frame_id": True},
            "non numeric timestamp": {**base, "timestamp": "now"},
            "unknown gesture": {**base, "gesture": "Victory"},
            "empty session": {**base, "session_id": ""},
            "validity not bool": {**base, "gaze_valid": 1},
        }
        for name, payload in cases.items():
            with self.subTest(name), self.assertRaises(MessageError):
                QuestMessage.from_dict(payload)

    def test_accepts_uv_at_the_boundaries(self) -> None:
        message = QuestMessage.from_dict(
            {**packet(1).to_dict(), "gaze_uv": [0.0, 0.0], "hand_uv": [1.0, 1.0]}
        )
        self.assertEqual(message.gaze_uv, (0.0, 0.0))
        self.assertEqual(message.hand_uv, (1.0, 1.0))


class LegacyPacketTest(unittest.TestCase):
    def test_detects_the_old_unity_format(self) -> None:
        self.assertTrue(is_legacy_payload({"gaze_x": 0.1, "gaze_y": 0.2, "gesture": "Pinch"}))
        self.assertFalse(is_legacy_payload(packet(1).to_dict()))

    def test_centre_fallback_means_gaze_is_invalid(self) -> None:
        message = from_legacy_dict({"gaze_x": 0.5, "gaze_y": 0.5}, 1, 0.0)
        self.assertFalse(message.gaze_valid)

    def test_clamped_edge_means_gaze_left_the_screen(self) -> None:
        message = from_legacy_dict({"gaze_x": 1.0, "gaze_y": 0.3}, 1, 0.0)
        self.assertFalse(message.gaze_valid)

    def test_keeps_gaze_and_never_claims_a_hand_position(self) -> None:
        message = from_legacy_dict({"gaze_x": 0.25, "gaze_y": 0.75}, 3, 1.0)
        self.assertTrue(message.gaze_valid)
        self.assertEqual(message.gaze_uv, (0.25, 0.75))
        self.assertFalse(message.hand_valid)

    def test_maps_old_gesture_names_and_ignores_low_confidence(self) -> None:
        cases = {
            ("Pinch", 0.9): Gesture.EXECUTE,
            ("Victory", 0.9): Gesture.CANCEL,
            ("Thumb_Down", 0.9): Gesture.E_STOP,
            ("Closed_Fist", 0.9): Gesture.RESET,
            ("Pointing_Up", 0.9): Gesture.NONE,
            ("Pinch", 0.2): Gesture.NONE,
        }
        for (name, confidence), expected in cases.items():
            with self.subTest(name=name, confidence=confidence):
                message = from_legacy_dict(
                    {"gaze_x": 0.3, "gaze_y": 0.3, "gesture": name, "confidence": confidence},
                    1, 0.0,
                )
                self.assertEqual(message.gesture, expected)


def tracking(**over):
    base = {
        "type": "tracking", "sequence": 10, "timestamp_ms": 1789631653649,
        "tracking_valid": True, "head_valid": True, "hand_valid": True, "pointer_valid": True,
        "head_on_video": True, "hand_on_video": True,
        "head_x": 0.25, "head_y": 0.75, "hand_x": 0.3, "hand_y": 0.7,
        "aligned": True, "alignment_distance": 0.02, "dwell_progress": 0.4,
        "interaction_state": "Aiming", "selection_id": 3, "hand_tracking_confidence": 1,
        "active_labels": ["Paper", "Rock", "Scissors"],
        "active_values": [False, False, False], "active_seconds": [0, 0, 0],
    }
    base.update(over)
    return base


class TrackingPacketTest(unittest.TestCase):
    def test_detects_the_tracking_format(self) -> None:
        self.assertTrue(is_tracking_payload(tracking()))
        self.assertFalse(is_tracking_payload(packet(1).to_dict()))

    def test_reads_positions_sequence_and_time(self) -> None:
        m = from_tracking_dict(tracking())
        self.assertEqual((m.frame_id, m.gaze_uv, m.hand_uv), (10, (0.25, 0.75), (0.3, 0.7)))
        self.assertAlmostEqual(m.timestamp, 1789631653.649)
        self.assertTrue(m.gaze_valid and m.hand_valid)
        self.assertEqual(m.extras["state"], "Aiming")

    def test_off_video_or_invalid_means_no_point(self) -> None:
        self.assertFalse(from_tracking_dict(tracking(head_on_video=False)).gaze_valid)
        self.assertFalse(from_tracking_dict(tracking(head_valid=False)).gaze_valid)
        self.assertFalse(from_tracking_dict(tracking(hand_on_video=False)).hand_valid)
        self.assertFalse(from_tracking_dict(tracking(pointer_valid=False)).hand_valid)

    def test_gestures_only_fire_when_mapped(self) -> None:
        rock = tracking(active_values=[False, True, False])
        self.assertEqual(from_tracking_dict(rock).gesture, Gesture.NONE)
        mapped = from_tracking_dict(rock, parse_gesture_map("Rock=EXECUTE, Scissors=cancel"))
        self.assertEqual(mapped.gesture, Gesture.EXECUTE)
        self.assertEqual(mapped.extras["active"], ["Rock"])

    def test_rejects_packets_without_sequence(self) -> None:
        bad = tracking(); del bad["sequence"]
        with self.assertRaises(MessageError):
            from_tracking_dict(bad)


class QuestAdapterTest(unittest.TestCase):
    def setUp(self) -> None:
        self.adapter = QuestAdapter(AdapterConfig(image_width=1280, image_height=720))

    def test_maps_uv_to_pixels_without_flipping_the_y_axis(self) -> None:
        # v = 0.25 is a quarter of the way DOWN the image, so y must be 180,
        # not 540. A flip here would mirror every selection about the centre.
        result = self.adapter.process(packet(1, gaze_uv=(0.5, 0.25)), 0.0)
        self.assertEqual(result.gaze_xy, (640.0, 180.0))

    def test_invalid_tracking_becomes_none_instead_of_a_stale_point(self) -> None:
        self.adapter.process(packet(1), 0.0)
        result = self.adapter.process(packet(2, gaze_valid=False, hand_valid=True), 0.0)
        self.assertIsNone(result.gaze_xy)
        self.assertIsNotNone(result.hand_xy)

    def test_held_gesture_fires_exactly_once(self) -> None:
        commands = []
        for frame_id in range(1, 11):
            gesture = Gesture.EXECUTE if frame_id >= 3 else Gesture.NONE
            result = self.adapter.process(packet(frame_id, gesture), 0.0)
            if result.command is not None:
                commands.append(result.command)
        self.assertEqual(commands, [Command.EXECUTE])

    def test_gesture_can_fire_again_after_returning_to_none(self) -> None:
        sequence = [Gesture.EXECUTE, Gesture.NONE, Gesture.EXECUTE]
        commands = [
            result.command
            for index, gesture in enumerate(sequence, start=1)
            for result in [self.adapter.process(packet(index, gesture), 0.0)]
            if result.command is not None
        ]
        self.assertEqual(commands, [Command.EXECUTE, Command.EXECUTE])

    def test_rejects_duplicate_and_out_of_order_frames(self) -> None:
        self.adapter.process(packet(5), 0.0)
        self.assertEqual(
            self.adapter.process(packet(5), 0.0).reject_reason,
            RejectReason.DUPLICATE_FRAME,
        )
        self.assertEqual(
            self.adapter.process(packet(4), 0.0).reject_reason,
            RejectReason.OUT_OF_ORDER,
        )

    def test_rejects_packets_older_than_the_delay_budget(self) -> None:
        # The first packet defines the clock offset; the second arrives 400 ms
        # later in headset time than in PC time, so it is 400 ms stale.
        self.adapter.process(packet(1, timestamp=10.0), 100.0)
        result = self.adapter.process(packet(2, timestamp=10.1), 100.5)
        self.assertEqual(result.reject_reason, RejectReason.STALE)
        self.assertAlmostEqual(result.delay_seconds, 0.4, places=6)

    def test_clock_offset_absorbs_a_constant_skew(self) -> None:
        # Headset clock is 1000 s behind the PC clock. Nothing should be stale.
        for frame_id in range(1, 20):
            result = self.adapter.process(
                packet(frame_id, timestamp=frame_id * 0.033),
                1000.0 + frame_id * 0.033,
            )
            self.assertTrue(result.accepted, f"frame {frame_id} wrongly rejected")

    def test_disconnect_blocks_packets_and_disarms_the_held_gesture(self) -> None:
        self.adapter.process(packet(1, Gesture.EXECUTE), 0.0)
        self.adapter.set_connected(False)
        self.assertEqual(
            self.adapter.process(packet(2), 0.0).reject_reason,
            RejectReason.DISCONNECTED,
        )
        # Reconnecting while the hand still holds EXECUTE must not re-fire it
        # until the pose is released and made again.
        self.adapter.set_connected(True)
        result = self.adapter.process(packet(3, Gesture.EXECUTE), 0.0)
        self.assertEqual(result.command, Command.EXECUTE)

    def test_a_new_session_restarts_frame_numbering(self) -> None:
        self.adapter.process(packet(100), 0.0)
        result = self.adapter.process(packet(1, session_id="q2"), 0.0)
        self.assertTrue(result.accepted)


class _FakeSupervisor:
    """Records the calls a Supervisor would receive."""

    def __init__(self) -> None:
        self.updates: list[tuple[object, object]] = []
        self.calls: list[str] = []

    def update(self, gaze_xy, hand_xy, now):  # noqa: ANN001
        self.updates.append((gaze_xy, hand_xy))
        return "status"

    def status(self, now=None):  # noqa: ANN001
        return "status"

    def request_execute(self, now=None):  # noqa: ANN001
        self.calls.append("execute")

    def cancel(self, now=None):  # noqa: ANN001
        self.calls.append("cancel")

    def emergency_stop(self, now=None):  # noqa: ANN001
        self.calls.append("estop")

    def reset_for_next_task(self):
        self.calls.append("reset")


class SupervisorBridgeTest(unittest.TestCase):
    def test_each_gesture_reaches_the_matching_supervisor_call(self) -> None:
        adapter = QuestAdapter(AdapterConfig(640, 480))
        supervisor = _FakeSupervisor()
        bridge = SupervisorBridge(supervisor)
        sequence = [
            Gesture.EXECUTE,
            Gesture.NONE,
            Gesture.CANCEL,
            Gesture.NONE,
            Gesture.E_STOP,
            Gesture.NONE,
            Gesture.RESET,
        ]
        for frame_id, gesture in enumerate(sequence, start=1):
            bridge.apply(adapter.process(packet(frame_id, gesture), 0.0), 0.0)
        self.assertEqual(supervisor.calls, ["execute", "cancel", "estop", "reset"])

    def test_rejected_packets_do_not_reach_the_supervisor(self) -> None:
        adapter = QuestAdapter(AdapterConfig(640, 480))
        supervisor = _FakeSupervisor()
        bridge = SupervisorBridge(supervisor)
        bridge.apply(adapter.process(packet(5), 0.0), 0.0)
        bridge.apply(adapter.process(packet(5), 0.0), 0.0)   # duplicate
        self.assertEqual(len(supervisor.updates), 1)


class ReplayScriptTest(unittest.TestCase):
    def test_demo_script_holds_the_pose_and_still_fires_once(self) -> None:
        adapter = QuestAdapter(AdapterConfig(1280, 720))
        messages = list(script_to_messages(DEMO_SCRIPT))
        self.assertGreater(len(messages), 60)
        commands = [
            result.command
            for message in messages
            for result in [adapter.process(message, message.timestamp)]
            if result.command is not None
        ]
        self.assertEqual(commands, [Command.EXECUTE])


if __name__ == "__main__":
    unittest.main()


# ── 원본 기록과 hand_joints 기록 통로 (2026-11-10) ───────────────────────────

def test_hand_joints_are_recorded_but_not_fed_to_adapter():
    """hand_joints 는 원본 기록(on_raw)으로만 가고, 입력 처리(adapter)·잘못된 패킷 집계에는 들어가지 않는다."""
    import asyncio
    import json as _json
    from perception.input.websocket_server import QuestInputServer

    class FakeAdapter:
        def __init__(self):
            self.seen = []
        def set_connected(self, v):
            pass
        def process(self, message, now):
            self.seen.append(message)
            class R:
                accepted = True
            return R()

    class FakeConnection:
        def __init__(self, items):
            self.items = items
        def __aiter__(self):
            self._it = iter(self.items)
            return self
        async def __anext__(self):
            try:
                return next(self._it)
            except StopIteration:
                raise StopAsyncIteration
        async def close(self, code=None, reason=None):
            pass

    tracking = _json.dumps({"type": "tracking", "sequence": 1, "timestamp_ms": 1000,
                            "head_valid": True, "head_on_video": True, "head_x": 0.4, "head_y": 0.5,
                            "hand_valid": True, "hand_on_video": True, "hand_x": 0.4, "hand_y": 0.5})
    hands = '{"type":"hand_joints","sequence":1,"timestamp_ms":1000,"left":{"valid":false,"high":false},' \
            '"right":{"valid":true,"high":true,"ids":[0,1],"p":[0,0,0,0.1,0,0],"q":[0,0,0,1,0,0,0,1]}}'
    adapter = FakeAdapter()
    server = QuestInputServer(adapter)
    raws = []
    server.on_raw = raws.append
    asyncio.run(server.handler(FakeConnection([tracking, hands])))
    assert raws == [tracking, hands]
    assert len(adapter.seen) == 1
    assert server.stats.side == 1 and server.stats.invalid == 0
