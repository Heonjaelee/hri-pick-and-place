from __future__ import annotations

import time
from dataclasses import dataclass
from enum import Enum

from perception.interaction.models import PickPlaceCommand
from perception.interaction.state_machine import (
    InteractionState,
    PickPlaceStateMachine,
)
from perception.robot.mock_robot import (
    MockRobot,
    RobotExecutionState,
    RobotExecutionStatus,
)

from .mock_scene import MockScene


class SupervisorState(str, Enum):
    BOOT = "BOOT"
    INITIALIZING = "INITIALIZING"
    SCENE_SETUP = "SCENE_SETUP"
    READY = "READY"
    PRE_EXECUTION_CHECK = "PRE_EXECUTION_CHECK"
    EXECUTING = "EXECUTING"
    WAIT_ARM_CLEAR = "WAIT_ARM_CLEAR"
    VERIFYING = "VERIFYING"
    COMPLETE = "COMPLETE"
    RECOVERY = "RECOVERY"
    FAULT = "FAULT"
    E_STOP = "E_STOP"


@dataclass(frozen=True)
class SupervisorConfig:
    dwell_seconds: float = 0.6
    minimum_agreement_ratio: float = 0.8
    source_hit_margin_px: float = 8.0
    arm_clear_seconds: float = 0.3
    verification_required_frames: int = 4
    verification_max_frames: int = 5

    def __post_init__(self) -> None:
        if self.arm_clear_seconds < 0:
            raise ValueError("arm_clear_seconds cannot be negative")
        if self.verification_required_frames <= 0:
            raise ValueError("verification_required_frames must be positive")
        if self.verification_max_frames < self.verification_required_frames:
            raise ValueError(
                "verification_max_frames must be >= verification_required_frames"
            )


@dataclass(frozen=True)
class SupervisorStatus:
    state: SupervisorState
    interaction_state: InteractionState
    robot: RobotExecutionStatus
    scene_version: int
    command_id: str | None
    verification_samples: int
    verification_consecutive: int
    message: str
    error: str | None


class SupervisorFSM:
    """Coordinates interaction, prechecks, robot execution, and verification."""

    def __init__(
        self,
        scene: MockScene,
        robot: MockRobot | None = None,
        config: SupervisorConfig | None = None,
    ) -> None:
        self.scene = scene
        self.robot = robot or MockRobot()
        self.config = config or SupervisorConfig()
        self.state = SupervisorState.BOOT
        self.selection = self._new_selection()
        self.active_command: PickPlaceCommand | None = None
        self.message = "Supervisor created."
        self.error: str | None = None
        self._arm_clear_started: float | None = None
        self._verification_samples = 0
        self._verification_consecutive = 0
        self._force_verification_failure = False
        self.initialize()

    def initialize(self) -> None:
        if self.state != SupervisorState.BOOT:
            raise RuntimeError("Supervisor can only initialize from BOOT")
        self.state = SupervisorState.INITIALIZING
        self.scene.validate()
        if self.robot.active:
            self._set_fault("Robot is active during initialization")
            return
        self.state = SupervisorState.SCENE_SETUP
        self.selection = self._new_selection()
        self.state = SupervisorState.READY
        self.message = "Scene ready; select a source object."

    def update(
        self,
        gaze_xy: tuple[float, float] | None,
        hand_xy: tuple[float, float] | None,
        now: float | None = None,
    ) -> SupervisorStatus:
        now = time.monotonic() if now is None else float(now)

        if self.state == SupervisorState.READY:
            self.selection.update(gaze_xy, hand_xy, now)
            self.message = self._selection_message()

        elif self.state == SupervisorState.PRE_EXECUTION_CHECK:
            failures = self._precheck_failures()
            if failures:
                self._enter_recovery("Precheck failed: " + "; ".join(failures))
            else:
                assert self.active_command is not None
                self.robot.start(self.active_command, now)
                self.state = SupervisorState.EXECUTING
                self.message = "Precheck passed; mock robot execution started."

        elif self.state == SupervisorState.EXECUTING:
            robot_status = self.robot.update(now)
            if robot_status.state == RobotExecutionState.DONE:
                self.state = SupervisorState.WAIT_ARM_CLEAR
                self._arm_clear_started = now
                self.message = "Robot done; waiting for the camera view to clear."
            elif robot_status.state in {
                RobotExecutionState.CANCELLED,
                RobotExecutionState.FAILED,
            }:
                reason = robot_status.error or robot_status.state.value
                self._enter_recovery(f"Robot execution ended: {reason}")

        elif self.state == SupervisorState.WAIT_ARM_CLEAR:
            assert self._arm_clear_started is not None
            if now - self._arm_clear_started >= self.config.arm_clear_seconds:
                if not self._force_verification_failure:
                    try:
                        assert self.active_command is not None
                        self.scene.apply_successful_move(self.active_command)
                    except ValueError as exc:
                        self._enter_recovery(f"Mock scene update failed: {exc}")
                        return self.status(now)
                self.state = SupervisorState.VERIFYING
                self._verification_samples = 0
                self._verification_consecutive = 0
                self.message = "Camera clear; verifying occupancy change."

        elif self.state == SupervisorState.VERIFYING:
            assert self.active_command is not None
            passed, detail = self.scene.verify_move(self.active_command)
            self._verification_samples += 1
            if passed:
                self._verification_consecutive += 1
            else:
                self._verification_consecutive = 0
            self.message = f"Verification: {detail}."

            if (
                self._verification_consecutive
                >= self.config.verification_required_frames
            ):
                self.selection.finish_execution(success=True)
                self.state = SupervisorState.COMPLETE
                self.message = "Pick-and-place verified successfully."
                self._force_verification_failure = False
            elif self._verification_samples >= self.config.verification_max_frames:
                self._enter_recovery(f"Verification failed: {detail}")

        return self.status(now)

    def request_execute(self, now: float | None = None) -> PickPlaceCommand | None:
        del now  # Kept for a uniform event API; command timestamps use wall time.
        if self.state != SupervisorState.READY:
            return None
        command = self.selection.execute()
        if command is None:
            self.message = "Source and destination must be locked before execute."
            return None
        self.active_command = command
        self._reset_verification_counters()
        self.state = SupervisorState.PRE_EXECUTION_CHECK
        self.error = None
        self.message = "Execute requested; checking scene and safety guards."
        return command

    def cancel(self, now: float | None = None) -> None:
        now = time.monotonic() if now is None else float(now)
        if self.state == SupervisorState.READY:
            self.selection.reset()
            self.message = "Selection cancelled."
        elif self.state == SupervisorState.PRE_EXECUTION_CHECK:
            self.selection.reset()
            self.active_command = None
            self.state = SupervisorState.READY
            self.message = "Execution cancelled before robot start."
        elif self.state == SupervisorState.EXECUTING:
            if self.robot.cancel(now):
                self.message = "Cancel requested; robot is retreating safely."
        elif self.state in {
            SupervisorState.WAIT_ARM_CLEAR,
            SupervisorState.VERIFYING,
        }:
            self._enter_recovery("Post-execution verification cancelled")
        elif self.state == SupervisorState.COMPLETE:
            self.reset_for_next_task()

    def inject_robot_failure(
        self, reason: str = "failure injected from supervisor", now: float | None = None
    ) -> bool:
        if self.state != SupervisorState.EXECUTING:
            return False
        return self.robot.inject_failure(reason, now)

    def force_next_verification_failure(self) -> bool:
        if self.state not in {
            SupervisorState.READY,
            SupervisorState.PRE_EXECUTION_CHECK,
            SupervisorState.EXECUTING,
        }:
            return False
        self._force_verification_failure = True
        self.message = "Next mock occupancy verification will fail."
        return True

    def reset_for_next_task(self) -> None:
        if self.state != SupervisorState.COMPLETE:
            raise RuntimeError("A new task can only start after COMPLETE")
        self.robot.reset()
        self.active_command = None
        self.selection = self._new_selection()
        self._reset_verification_counters()
        self.state = SupervisorState.READY
        self.error = None
        self.message = "Ready for the next source selection."

    def manual_recovery_complete(self, object_returned_to_source: bool) -> bool:
        if self.state not in {SupervisorState.RECOVERY, SupervisorState.FAULT}:
            return False
        if not object_returned_to_source:
            self.message = "Recovery blocked until the object location is confirmed."
            return False
        if self.robot.active:
            return False
        self.robot.reset()
        self.active_command = None
        self.selection = self._new_selection()
        self._reset_verification_counters()
        self.state = SupervisorState.READY
        self.error = None
        self._force_verification_failure = False
        self.message = "Manual recovery confirmed; ready for a new task."
        return True

    def emergency_stop(self, now: float | None = None) -> None:
        if self.robot.active:
            self.robot.inject_failure("emergency stop", now)
        if self.selection.state == InteractionState.EXECUTING:
            self.selection.finish_execution(success=False)
        self.state = SupervisorState.E_STOP
        self.error = "Emergency stop requested"
        self.message = "E_STOP latched; manual confirmation is required."

    def reset_emergency_stop(self, scene_confirmed_safe: bool) -> bool:
        if self.state != SupervisorState.E_STOP or not scene_confirmed_safe:
            return False
        self.robot.reset()
        self.active_command = None
        self.selection = self._new_selection()
        self._reset_verification_counters()
        self.state = SupervisorState.READY
        self.error = None
        self.message = "E_STOP reset after manual safety confirmation."
        return True

    def status(self, now: float | None = None) -> SupervisorStatus:
        return SupervisorStatus(
            state=self.state,
            interaction_state=self.selection.state,
            robot=self.robot.status(now),
            scene_version=self.scene.version,
            command_id=(
                self.active_command.command_id if self.active_command else None
            ),
            verification_samples=self._verification_samples,
            verification_consecutive=self._verification_consecutive,
            message=self.message,
            error=self.error,
        )

    def _new_selection(self) -> PickPlaceStateMachine:
        return PickPlaceStateMachine(
            self.scene.physical_objects,
            self.scene.square_objects,
            dwell_seconds=self.config.dwell_seconds,
            minimum_agreement_ratio=self.config.minimum_agreement_ratio,
            source_hit_margin_px=self.config.source_hit_margin_px,
        )

    def _precheck_failures(self) -> list[str]:
        command = self.active_command
        if command is None:
            return ["active command is missing"]
        failures: list[str] = []
        source = next(
            (
                physical
                for physical in self.scene.physical_objects
                if physical.object_id == command.source_object_id
            ),
            None,
        )
        if source is None:
            failures.append("source object disappeared")
        elif source.square_id != command.source_square_id:
            failures.append("source object moved after selection")
        elif command.source_square_id is not None:
            source_square = self.scene.square_objects.get(command.source_square_id)
            if source_square is None or source_square.occupied_by != source.object_id:
                failures.append("source occupancy changed")

        destination = self.scene.square_objects.get(command.destination_square_id)
        if destination is None:
            failures.append("destination square is missing")
        elif destination.occupied:
            failures.append("destination became occupied")

        sx, sy = command.source_board_xy
        dx, dy = command.destination_board_xy
        if not (0 <= sx < 8 and 0 <= sy < 8):
            failures.append("source is outside the board workspace")
        if not (0 <= dx < 8 and 0 <= dy < 8):
            failures.append("destination is outside the board workspace")
        if self.robot.active:
            failures.append("robot is already active")
        return failures

    def _enter_recovery(self, reason: str) -> None:
        if self.selection.state == InteractionState.EXECUTING:
            self.selection.finish_execution(success=False)
        self.state = SupervisorState.RECOVERY
        self.error = reason
        self.message = reason

    def _set_fault(self, reason: str) -> None:
        self.state = SupervisorState.FAULT
        self.error = reason
        self.message = reason

    def _selection_message(self) -> str:
        messages = {
            InteractionState.SELECT_SOURCE: "Select a source PhysicalObject.",
            InteractionState.SELECT_DESTINATION: "Select an empty destination SquareObject.",
            InteractionState.WAIT_EXECUTE: "Selection locked; press execute or cancel.",
            InteractionState.EXECUTING: "Selection command is executing.",
            InteractionState.COMPLETE: "Selection command completed.",
            InteractionState.ERROR: "Selection command failed.",
        }
        return messages[self.selection.state]

    def _reset_verification_counters(self) -> None:
        self._arm_clear_started = None
        self._verification_samples = 0
        self._verification_consecutive = 0