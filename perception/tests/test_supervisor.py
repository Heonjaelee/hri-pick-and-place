from __future__ import annotations

import unittest
from dataclasses import replace

import numpy as np

from perception.interaction.state_machine import InteractionState
from perception.interaction.targeting import build_scene_objects
from perception.pipeline.board_geometry import grid_polygons
from perception.robot.mock_robot import RobotExecutionState
from perception.supervisor import (
    MockScene,
    SupervisorConfig,
    SupervisorFSM,
    SupervisorState,
)


class SupervisorFSMTest(unittest.TestCase):
    def setUp(self) -> None:
        corners = np.float32([[80, 40], [560, 40], [560, 520], [80, 520]])
        grid = grid_polygons(corners)
        physical, squares = build_scene_objects(
            [grid["b2"], grid["f6"]], corners, [0.95, 0.90]
        )
        self.supervisor = SupervisorFSM(
            MockScene(physical, squares),
            config=SupervisorConfig(
                dwell_seconds=0.6,
                arm_clear_seconds=0.3,
                verification_required_frames=2,
                verification_max_frames=3,
            ),
        )
        self.source_xy = squares["b2"].image_center
        self.destination_xy = squares["c3"].image_center

    def lock_selection(self) -> None:
        for now in (0.0, 0.2, 0.4, 0.61):
            self.supervisor.update(self.source_xy, self.source_xy, now)
        self.assertEqual(
            self.supervisor.selection.state, InteractionState.SELECT_DESTINATION
        )
        for now in (0.7, 0.9, 1.1, 1.31):
            self.supervisor.update(self.destination_xy, self.destination_xy, now)
        self.assertEqual(
            self.supervisor.selection.state, InteractionState.WAIT_EXECUTE
        )

    def start_execution(self) -> None:
        self.lock_selection()
        command = self.supervisor.request_execute(now=1.31)
        self.assertIsNotNone(command)
        self.assertEqual(
            self.supervisor.state, SupervisorState.PRE_EXECUTION_CHECK
        )
        self.supervisor.update(None, None, 1.32)
        self.assertEqual(self.supervisor.state, SupervisorState.EXECUTING)

    def test_normal_path_updates_and_verifies_occupancy(self) -> None:
        self.start_execution()
        self.supervisor.update(None, None, 6.0)
        self.assertEqual(self.supervisor.state, SupervisorState.WAIT_ARM_CLEAR)
        self.supervisor.update(None, None, 6.31)
        self.assertEqual(self.supervisor.state, SupervisorState.VERIFYING)
        self.supervisor.update(None, None, 6.32)
        self.supervisor.update(None, None, 6.33)
        self.assertEqual(self.supervisor.state, SupervisorState.COMPLETE)
        self.assertFalse(self.supervisor.scene.square_objects["b2"].occupied)
        self.assertEqual(
            self.supervisor.scene.square_objects["c3"].occupied_by, "piece_00"
        )

        self.supervisor.reset_for_next_task()
        self.assertEqual(self.supervisor.state, SupervisorState.READY)
        self.assertFalse(self.supervisor.selection.square_objects["c3"].selectable)
        reset_status = self.supervisor.status(now=6.34)
        self.assertEqual(reset_status.verification_samples, 0)
        self.assertEqual(reset_status.verification_consecutive, 0)

    def test_precheck_rejects_destination_that_became_occupied(self) -> None:
        self.lock_selection()
        self.supervisor.request_execute(now=1.31)
        destination = self.supervisor.scene.square_objects["c3"]
        self.supervisor.scene.square_objects["c3"] = replace(
            destination, occupied_by="piece_01"
        )
        self.supervisor.update(None, None, 1.32)
        self.assertEqual(self.supervisor.state, SupervisorState.RECOVERY)
        self.assertIn("destination became occupied", self.supervisor.error)

    def test_cancel_after_grasp_reaches_recovery_holding_object(self) -> None:
        self.start_execution()
        self.supervisor.update(None, None, 3.1)
        self.assertTrue(self.supervisor.robot.holding_object)
        self.supervisor.cancel(now=3.1)
        self.assertEqual(
            self.supervisor.robot.state, RobotExecutionState.SAFE_RETREAT
        )
        self.supervisor.update(None, None, 3.61)
        self.assertEqual(self.supervisor.state, SupervisorState.RECOVERY)
        self.assertTrue(self.supervisor.robot.holding_object)

    def test_injected_robot_failure_enters_recovery(self) -> None:
        self.start_execution()
        self.assertTrue(
            self.supervisor.inject_robot_failure("test failure", now=2.0)
        )
        self.supervisor.update(None, None, 2.01)
        self.assertEqual(self.supervisor.state, SupervisorState.RECOVERY)
        self.assertIn("test failure", self.supervisor.error)

    def test_verification_failure_enters_recovery_without_scene_move(self) -> None:
        self.start_execution()
        self.assertTrue(self.supervisor.force_next_verification_failure())
        self.supervisor.update(None, None, 6.0)
        self.supervisor.update(None, None, 6.31)
        for now in (6.32, 6.33, 6.34):
            self.supervisor.update(None, None, now)
        self.assertEqual(self.supervisor.state, SupervisorState.RECOVERY)
        self.assertTrue(self.supervisor.scene.square_objects["b2"].occupied)
        self.assertFalse(self.supervisor.scene.square_objects["c3"].occupied)

    def test_emergency_stop_is_latched_until_manual_confirmation(self) -> None:
        self.start_execution()
        self.supervisor.emergency_stop(now=2.0)
        self.assertEqual(self.supervisor.state, SupervisorState.E_STOP)
        self.assertFalse(self.supervisor.reset_emergency_stop(False))
        self.assertEqual(self.supervisor.state, SupervisorState.E_STOP)
        self.assertTrue(self.supervisor.reset_emergency_stop(True))
        self.assertEqual(self.supervisor.state, SupervisorState.READY)


if __name__ == "__main__":
    unittest.main()