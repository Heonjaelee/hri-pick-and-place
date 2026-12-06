from __future__ import annotations

import time
from dataclasses import dataclass
from enum import Enum
from typing import ClassVar

from perception.interaction.models import PickPlaceCommand


class RobotExecutionState(str, Enum):
    IDLE = "IDLE"
    MOVE_PREGRASP = "MOVE_PREGRASP"
    DESCEND_PICK = "DESCEND_PICK"
    CLOSE_GRIPPER = "CLOSE_GRIPPER"
    LIFT_OBJECT = "LIFT_OBJECT"
    MOVE_PREPLACE = "MOVE_PREPLACE"
    DESCEND_PLACE = "DESCEND_PLACE"
    OPEN_GRIPPER = "OPEN_GRIPPER"
    RETREAT = "RETREAT"
    SAFE_RETREAT = "SAFE_RETREAT"
    DONE = "DONE"
    CANCELLED = "CANCELLED"
    FAILED = "FAILED"


ACTIVE_STATES = {
    RobotExecutionState.MOVE_PREGRASP,
    RobotExecutionState.DESCEND_PICK,
    RobotExecutionState.CLOSE_GRIPPER,
    RobotExecutionState.LIFT_OBJECT,
    RobotExecutionState.MOVE_PREPLACE,
    RobotExecutionState.DESCEND_PLACE,
    RobotExecutionState.OPEN_GRIPPER,
    RobotExecutionState.RETREAT,
    RobotExecutionState.SAFE_RETREAT,
}


@dataclass(frozen=True)
class RobotPose:
    """Mock pose in board coordinates; z is a normalized height."""

    x: float
    y: float
    z: float

    def interpolate(self, other: RobotPose, ratio: float) -> RobotPose:
        ratio = min(1.0, max(0.0, float(ratio)))
        return RobotPose(
            x=self.x + (other.x - self.x) * ratio,
            y=self.y + (other.y - self.y) * ratio,
            z=self.z + (other.z - self.z) * ratio,
        )


@dataclass(frozen=True)
class MockRobotConfig:
    home_board_xy: tuple[float, float] = (4.0, -1.0)
    safe_z: float = 1.0
    pick_z: float = 0.0
    place_z: float = 0.0
    move_pregrasp_seconds: float = 0.7
    descend_pick_seconds: float = 0.5
    close_gripper_seconds: float = 0.4
    lift_seconds: float = 0.5
    move_preplace_seconds: float = 0.8
    descend_place_seconds: float = 0.5
    open_gripper_seconds: float = 0.4
    retreat_seconds: float = 0.5
    time_scale: float = 1.0

    def __post_init__(self) -> None:
        if self.time_scale <= 0:
            raise ValueError("time_scale must be positive")
        durations = (
            self.move_pregrasp_seconds,
            self.descend_pick_seconds,
            self.close_gripper_seconds,
            self.lift_seconds,
            self.move_preplace_seconds,
            self.descend_place_seconds,
            self.open_gripper_seconds,
            self.retreat_seconds,
        )
        if any(duration <= 0 for duration in durations):
            raise ValueError("all mock robot durations must be positive")


@dataclass(frozen=True)
class RobotExecutionStatus:
    state: RobotExecutionState
    pose: RobotPose
    progress: float
    holding_object: bool
    object_board_xy: tuple[float, float] | None
    command_id: str | None
    error: str | None


class MockRobot:
    """Time-driven Piper substitute with the same high-level command boundary."""

    _NEXT_STATE: ClassVar[dict[RobotExecutionState, RobotExecutionState]] = {
        RobotExecutionState.MOVE_PREGRASP: RobotExecutionState.DESCEND_PICK,
        RobotExecutionState.DESCEND_PICK: RobotExecutionState.CLOSE_GRIPPER,
        RobotExecutionState.CLOSE_GRIPPER: RobotExecutionState.LIFT_OBJECT,
        RobotExecutionState.LIFT_OBJECT: RobotExecutionState.MOVE_PREPLACE,
        RobotExecutionState.MOVE_PREPLACE: RobotExecutionState.DESCEND_PLACE,
        RobotExecutionState.DESCEND_PLACE: RobotExecutionState.OPEN_GRIPPER,
        RobotExecutionState.OPEN_GRIPPER: RobotExecutionState.RETREAT,
        RobotExecutionState.RETREAT: RobotExecutionState.DONE,
        RobotExecutionState.SAFE_RETREAT: RobotExecutionState.CANCELLED,
    }

    def __init__(self, config: MockRobotConfig | None = None) -> None:
        self.config = config or MockRobotConfig()
        home_x, home_y = self.config.home_board_xy
        self.pose = RobotPose(home_x, home_y, self.config.safe_z)
        self.state = RobotExecutionState.IDLE
        self.command: PickPlaceCommand | None = None
        self.holding_object = False
        self.placed = False
        self.error: str | None = None
        self._state_started = 0.0
        self._segment_start = self.pose
        self._segment_target = self.pose
        self._state_duration = 1.0

    @property
    def active(self) -> bool:
        return self.state in ACTIVE_STATES

    def start(self, command: PickPlaceCommand, now: float | None = None) -> None:
        if self.active:
            raise RuntimeError("MockRobot is already executing a command")
        if self.state not in {
            RobotExecutionState.IDLE,
            RobotExecutionState.DONE,
            RobotExecutionState.CANCELLED,
            RobotExecutionState.FAILED,
        }:
            raise RuntimeError(f"MockRobot cannot start from {self.state.value}")
        self.command = command
        self.holding_object = False
        self.placed = False
        self.error = None
        self._enter_state(
            RobotExecutionState.MOVE_PREGRASP,
            time.monotonic() if now is None else float(now),
        )

    def update(self, now: float | None = None) -> RobotExecutionStatus:
        now = time.monotonic() if now is None else float(now)
        while self.active:
            elapsed = max(0.0, now - self._state_started)
            if elapsed < self._state_duration:
                self.pose = self._segment_start.interpolate(
                    self._segment_target, elapsed / self._state_duration
                )
                break

            self.pose = self._segment_target
            completed_state = self.state
            self._apply_state_completion(completed_state)
            next_state = self._NEXT_STATE[completed_state]
            next_started = self._state_started + self._state_duration
            if next_state in {
                RobotExecutionState.DONE,
                RobotExecutionState.CANCELLED,
            }:
                self.state = next_state
                break
            self._enter_state(next_state, next_started)
        return self.status(now)

    def cancel(self, now: float | None = None) -> bool:
        now = time.monotonic() if now is None else float(now)
        self.update(now)
        if not self.active:
            return False
        self._enter_state(RobotExecutionState.SAFE_RETREAT, now)
        return True

    def inject_failure(self, reason: str = "injected mock failure", now: float | None = None) -> bool:
        now = time.monotonic() if now is None else float(now)
        self.update(now)
        if not self.active:
            return False
        self.state = RobotExecutionState.FAILED
        self.error = reason
        return True

    def reset(self) -> None:
        if self.active:
            raise RuntimeError("Cancel or finish the active robot command before reset")
        home_x, home_y = self.config.home_board_xy
        self.pose = RobotPose(home_x, home_y, self.config.safe_z)
        self.state = RobotExecutionState.IDLE
        self.command = None
        self.holding_object = False
        self.placed = False
        self.error = None

    def status(self, now: float | None = None) -> RobotExecutionStatus:
        now = time.monotonic() if now is None else float(now)
        progress = 0.0
        if self.active:
            progress = min(
                1.0,
                max(0.0, now - self._state_started) / self._state_duration,
            )
        object_board_xy: tuple[float, float] | None = None
        if self.command is not None:
            if self.placed:
                object_board_xy = self.command.destination_board_xy
            elif self.holding_object:
                object_board_xy = (self.pose.x, self.pose.y)
            else:
                object_board_xy = self.command.source_board_xy
        return RobotExecutionStatus(
            state=self.state,
            pose=self.pose,
            progress=progress,
            holding_object=self.holding_object,
            object_board_xy=object_board_xy,
            command_id=self.command.command_id if self.command else None,
            error=self.error,
        )

    def _duration(self, state: RobotExecutionState) -> float:
        values = {
            RobotExecutionState.MOVE_PREGRASP: self.config.move_pregrasp_seconds,
            RobotExecutionState.DESCEND_PICK: self.config.descend_pick_seconds,
            RobotExecutionState.CLOSE_GRIPPER: self.config.close_gripper_seconds,
            RobotExecutionState.LIFT_OBJECT: self.config.lift_seconds,
            RobotExecutionState.MOVE_PREPLACE: self.config.move_preplace_seconds,
            RobotExecutionState.DESCEND_PLACE: self.config.descend_place_seconds,
            RobotExecutionState.OPEN_GRIPPER: self.config.open_gripper_seconds,
            RobotExecutionState.RETREAT: self.config.retreat_seconds,
            RobotExecutionState.SAFE_RETREAT: self.config.retreat_seconds,
        }
        return values[state] * self.config.time_scale

    def _target_pose(self, state: RobotExecutionState) -> RobotPose:
        if self.command is None:
            raise RuntimeError("MockRobot has no active command")
        source_x, source_y = self.command.source_board_xy
        destination_x, destination_y = self.command.destination_board_xy
        targets = {
            RobotExecutionState.MOVE_PREGRASP: RobotPose(
                source_x, source_y, self.config.safe_z
            ),
            RobotExecutionState.DESCEND_PICK: RobotPose(
                source_x, source_y, self.config.pick_z
            ),
            RobotExecutionState.CLOSE_GRIPPER: self.pose,
            RobotExecutionState.LIFT_OBJECT: RobotPose(
                source_x, source_y, self.config.safe_z
            ),
            RobotExecutionState.MOVE_PREPLACE: RobotPose(
                destination_x, destination_y, self.config.safe_z
            ),
            RobotExecutionState.DESCEND_PLACE: RobotPose(
                destination_x, destination_y, self.config.place_z
            ),
            RobotExecutionState.OPEN_GRIPPER: self.pose,
            RobotExecutionState.RETREAT: RobotPose(
                destination_x, destination_y, self.config.safe_z
            ),
            RobotExecutionState.SAFE_RETREAT: RobotPose(
                self.pose.x, self.pose.y, self.config.safe_z
            ),
        }
        return targets[state]

    def _enter_state(self, state: RobotExecutionState, started: float) -> None:
        self.state = state
        self._state_started = float(started)
        self._segment_start = self.pose
        self._segment_target = self._target_pose(state)
        self._state_duration = self._duration(state)

    def _apply_state_completion(self, state: RobotExecutionState) -> None:
        if state == RobotExecutionState.CLOSE_GRIPPER:
            self.holding_object = True
        elif state == RobotExecutionState.OPEN_GRIPPER:
            self.holding_object = False
            self.placed = True