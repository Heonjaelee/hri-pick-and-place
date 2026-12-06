from __future__ import annotations

import time
import uuid
from collections import deque
from dataclasses import dataclass
from enum import Enum

from .models import PhysicalObject, PickPlaceCommand, SquareObject
from .targeting import physical_object_at, square_object_at


class InteractionState(str, Enum):
    SELECT_SOURCE = "SELECT_SOURCE"
    SELECT_DESTINATION = "SELECT_DESTINATION"
    WAIT_EXECUTE = "WAIT_EXECUTE"
    EXECUTING = "EXECUTING"
    COMPLETE = "COMPLETE"
    ERROR = "ERROR"


@dataclass(frozen=True)
class InteractionStatus:
    state: InteractionState
    gaze_target: str | None
    hand_target: str | None
    candidate_target: str | None
    dwell_progress: float
    agreement_ratio: float
    source_object_id: str | None
    destination_square_id: str | None


class _AgreementDwell:
    def __init__(self, dwell_seconds: float, minimum_ratio: float) -> None:
        if dwell_seconds <= 0:
            raise ValueError("dwell_seconds must be positive")
        if not 0 < minimum_ratio <= 1:
            raise ValueError("minimum_ratio must be in (0, 1]")
        self.dwell_seconds = float(dwell_seconds)
        self.minimum_ratio = float(minimum_ratio)
        self.samples: deque[tuple[float, str | None]] = deque()
        self.candidate: str | None = None
        self.candidate_since: float | None = None

    def reset(self) -> None:
        self.samples.clear()
        self.candidate = None
        self.candidate_since = None

    def update(
        self,
        gaze_target: str | None,
        hand_target: str | None,
        now: float,
    ) -> tuple[str | None, float, float]:
        agreed = gaze_target if gaze_target is not None and gaze_target == hand_target else None

        if agreed is not None and agreed != self.candidate:
            self.candidate = agreed
            self.candidate_since = now
            self.samples.clear()

        self.samples.append((now, agreed if agreed == self.candidate else None))
        window_start = now - self.dwell_seconds
        while self.samples and self.samples[0][0] < window_start:
            self.samples.popleft()

        if self.candidate is None or self.candidate_since is None:
            return None, 0.0, 0.0

        elapsed = max(0.0, now - self.candidate_since)
        progress = min(1.0, elapsed / self.dwell_seconds)
        matching = sum(target == self.candidate for _, target in self.samples)
        ratio = matching / max(1, len(self.samples))
        if elapsed >= self.dwell_seconds and len(self.samples) >= 2 and ratio >= self.minimum_ratio:
            locked = self.candidate
            self.reset()
            return locked, 1.0, ratio
        return None, progress, ratio


class PickPlaceStateMachine:
    """Pure Phase 2 FSM. It never moves hardware and only emits mock commands."""

    def __init__(
        self,
        physical_objects: list[PhysicalObject],
        square_objects: dict[str, SquareObject],
        dwell_seconds: float = 0.6,
        minimum_agreement_ratio: float = 0.8,
        source_hit_margin_px: float = 8.0,
    ) -> None:
        self.physical_objects = physical_objects
        self.square_objects = square_objects
        self.dwell = _AgreementDwell(dwell_seconds, minimum_agreement_ratio)
        self.source_hit_margin_px = float(source_hit_margin_px)
        self.state = InteractionState.SELECT_SOURCE
        self.source: PhysicalObject | None = None
        self.destination: SquareObject | None = None
        self.last_status = InteractionStatus(
            state=self.state,
            gaze_target=None,
            hand_target=None,
            candidate_target=None,
            dwell_progress=0.0,
            agreement_ratio=0.0,
            source_object_id=None,
            destination_square_id=None,
        )

    def reset(self) -> None:
        self.state = InteractionState.SELECT_SOURCE
        self.source = None
        self.destination = None
        self.dwell.reset()

    def update(
        self,
        gaze_xy: tuple[float, float] | None,
        hand_xy: tuple[float, float] | None,
        now: float | None = None,
    ) -> InteractionStatus:
        now = time.monotonic() if now is None else float(now)
        gaze_target: str | None = None
        hand_target: str | None = None

        if self.state == InteractionState.SELECT_SOURCE:
            gaze_object = physical_object_at(
                gaze_xy, self.physical_objects, self.source_hit_margin_px
            )
            hand_object = physical_object_at(
                hand_xy, self.physical_objects, self.source_hit_margin_px
            )
            gaze_target = gaze_object.object_id if gaze_object else None
            hand_target = hand_object.object_id if hand_object else None
            locked, progress, ratio = self.dwell.update(gaze_target, hand_target, now)
            if locked is not None:
                self.source = next(
                    physical for physical in self.physical_objects if physical.object_id == locked
                )
                self.state = InteractionState.SELECT_DESTINATION

        elif self.state == InteractionState.SELECT_DESTINATION:
            gaze_square = square_object_at(gaze_xy, self.square_objects)
            hand_square = square_object_at(hand_xy, self.square_objects)
            gaze_target = gaze_square.square_id if gaze_square else None
            hand_target = hand_square.square_id if hand_square else None
            locked, progress, ratio = self.dwell.update(gaze_target, hand_target, now)
            if locked is not None:
                self.destination = self.square_objects[locked]
                self.state = InteractionState.WAIT_EXECUTE
        else:
            progress = 0.0
            ratio = 0.0

        self.last_status = InteractionStatus(
            state=self.state,
            gaze_target=gaze_target,
            hand_target=hand_target,
            candidate_target=self.dwell.candidate,
            dwell_progress=progress,
            agreement_ratio=ratio,
            source_object_id=self.source.object_id if self.source else None,
            destination_square_id=self.destination.square_id if self.destination else None,
        )
        return self.last_status

    def execute(self, now: float | None = None) -> PickPlaceCommand | None:
        if (
            self.state != InteractionState.WAIT_EXECUTE
            or self.source is None
            or self.destination is None
        ):
            return None
        created_at = time.time() if now is None else float(now)
        command = PickPlaceCommand(
            command_id=str(uuid.uuid4()),
            source_object_id=self.source.object_id,
            source_square_id=self.source.square_id,
            source_image_xy=self.source.image_center,
            source_board_xy=self.source.board_xy,
            destination_square_id=self.destination.square_id,
            destination_board_xy=self.destination.board_center,
            destination_image_xy=self.destination.image_center,
            created_at=created_at,
        )
        self.state = InteractionState.EXECUTING
        return command

    def finish_execution(self, success: bool) -> None:
        if self.state != InteractionState.EXECUTING:
            raise RuntimeError("No interaction command is currently executing")
        self.state = InteractionState.COMPLETE if success else InteractionState.ERROR