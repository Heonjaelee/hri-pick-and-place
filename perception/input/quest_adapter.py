from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Callable

from perception.input.quest_message import Gesture, QuestMessage


class RejectReason(str, Enum):
    STALE = "STALE"
    DUPLICATE_FRAME = "DUPLICATE_FRAME"
    OUT_OF_ORDER = "OUT_OF_ORDER"
    SESSION_CHANGED = "SESSION_CHANGED"
    DISCONNECTED = "DISCONNECTED"


class Command(str, Enum):
    """A gesture that survived edge detection and is safe to act on."""

    EXECUTE = "EXECUTE"
    CANCEL = "CANCEL"
    E_STOP = "E_STOP"
    RESET = "RESET"


@dataclass(frozen=True)
class AdapterResult:
    """What the Supervisor should be fed for one packet."""

    accepted: bool
    gaze_xy: tuple[float, float] | None = None
    hand_xy: tuple[float, float] | None = None
    command: Command | None = None
    reject_reason: RejectReason | None = None
    delay_seconds: float | None = None


@dataclass
class AdapterConfig:
    image_width: int
    image_height: int
    max_delay_seconds: float = 0.300
    offset_window: int = 60

    def __post_init__(self) -> None:
        if self.image_width <= 0 or self.image_height <= 0:
            raise ValueError("image size must be positive")
        if self.max_delay_seconds <= 0:
            raise ValueError("max_delay_seconds must be positive")
        if self.offset_window <= 0:
            raise ValueError("offset_window must be positive")


_GESTURE_TO_COMMAND: dict[Gesture, Command] = {
    Gesture.EXECUTE: Command.EXECUTE,
    Gesture.CANCEL: Command.CANCEL,
    Gesture.E_STOP: Command.E_STOP,
    Gesture.RESET: Command.RESET,
}


class QuestAdapter:
    """Turns validated headset packets into Supervisor inputs.

    Three jobs, each of which is a bug if skipped:

    1. **UV to pixels.** ``gaze_uv`` is already top-left origin (see
       ``QuestMessage``), so pixels are ``u * width`` and ``v * height`` with no
       axis flip. An invalid modality becomes ``None`` rather than a stale point,
       which is what stops the dwell timer instead of locking a wrong target.

    2. **Freshness.** The headset clock and the PC clock are unrelated, so a raw
       ``pc_now - packet.timestamp`` is meaningless. We track the minimum observed
       difference over a sliding window as the clock offset and measure each
       packet's delay relative to that baseline. The minimum is the packet that
       travelled fastest, which is the best estimate of zero transport delay.

    3. **Rising edges.** The headset streams the same gesture for as long as the
       hand holds the pose, so a command fires only on the transition out of a
       different gesture. Without this one EXECUTE pose runs the command ~30
       times a second.
    """

    def __init__(self, config: AdapterConfig) -> None:
        self.config = config
        self._session_id: str | None = None
        self._last_frame_id: int | None = None
        self._last_gesture: Gesture = Gesture.NONE
        self._offsets: list[float] = []
        self._connected = True

    # -- connection state ---------------------------------------------------

    def set_connected(self, connected: bool) -> None:
        """A dropped link must not leave a live gesture armed for reconnection."""
        if connected and not self._connected:
            self._last_gesture = Gesture.NONE
            self._last_frame_id = None
            self._offsets.clear()
        self._connected = connected

    @property
    def connected(self) -> bool:
        return self._connected

    def reset_session(self) -> None:
        self._session_id = None
        self._last_frame_id = None
        self._last_gesture = Gesture.NONE
        self._offsets.clear()

    # -- main entry point ---------------------------------------------------

    def process(self, message: QuestMessage, pc_now: float) -> AdapterResult:
        if not self._connected:
            return AdapterResult(False, reject_reason=RejectReason.DISCONNECTED)

        if self._session_id is None:
            self._session_id = message.session_id
        elif message.session_id != self._session_id:
            self.reset_session()
            self._session_id = message.session_id

        if self._last_frame_id is not None:
            if message.frame_id == self._last_frame_id:
                return AdapterResult(False, reject_reason=RejectReason.DUPLICATE_FRAME)
            if message.frame_id < self._last_frame_id:
                return AdapterResult(False, reject_reason=RejectReason.OUT_OF_ORDER)

        delay = self._delay_seconds(message.timestamp, pc_now)
        if delay > self.config.max_delay_seconds:
            # Consume the frame id so a late packet cannot be replayed later.
            self._last_frame_id = message.frame_id
            return AdapterResult(
                False, reject_reason=RejectReason.STALE, delay_seconds=delay
            )

        self._last_frame_id = message.frame_id

        gaze_xy = self._to_pixels(message.gaze_uv) if message.gaze_valid else None
        hand_xy = self._to_pixels(message.hand_uv) if message.hand_valid else None

        command = None
        if message.gesture != self._last_gesture:
            command = _GESTURE_TO_COMMAND.get(message.gesture)
        self._last_gesture = message.gesture

        return AdapterResult(
            accepted=True,
            gaze_xy=gaze_xy,
            hand_xy=hand_xy,
            command=command,
            delay_seconds=delay,
        )

    # -- internals ----------------------------------------------------------

    def _to_pixels(self, uv: tuple[float, float]) -> tuple[float, float]:
        return (
            uv[0] * self.config.image_width,
            uv[1] * self.config.image_height,
        )

    def _delay_seconds(self, headset_timestamp: float, pc_now: float) -> float:
        difference = pc_now - headset_timestamp
        self._offsets.append(difference)
        if len(self._offsets) > self.config.offset_window:
            del self._offsets[0]
        return difference - min(self._offsets)


@dataclass
class SupervisorBridge:
    """Applies adapter results to a Supervisor-shaped object.

    Kept separate from :class:`QuestAdapter` so the adapter can be unit tested
    without a Supervisor, and so the same adapter can drive a different consumer.
    """

    supervisor: object
    on_command: Callable[[Command, object], None] | None = None
    last_command: Command | None = field(default=None, init=False)

    def apply(self, result: AdapterResult, now: float) -> object:
        if not result.accepted:
            return self.supervisor.status(now)

        status = self.supervisor.update(result.gaze_xy, result.hand_xy, now)

        if result.command is None:
            return status

        self.last_command = result.command
        if result.command is Command.EXECUTE:
            self.supervisor.request_execute(now)
        elif result.command is Command.CANCEL:
            self.supervisor.cancel(now)
        elif result.command is Command.E_STOP:
            self.supervisor.emergency_stop(now)
        elif result.command is Command.RESET:
            self.supervisor.reset_for_next_task()

        if self.on_command is not None:
            self.on_command(result.command, self.supervisor)
        return self.supervisor.status(now)
