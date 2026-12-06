from __future__ import annotations

import unittest

from perception.interaction.models import PickPlaceCommand
from perception.robot.mock_robot import MockRobot, RobotExecutionState


def test_command() -> PickPlaceCommand:
    return PickPlaceCommand(
        command_id="command-1",
        source_object_id="piece_03",
        source_square_id="d4",
        source_image_xy=(439.0, 259.0),
        source_board_xy=(3.4, 3.6),
        destination_square_id="d1",
        destination_board_xy=(3.5, 0.5),
        destination_image_xy=(402.0, 114.0),
        created_at=123.0,
    )


class MockRobotTest(unittest.TestCase):
    def test_runs_complete_pick_and_place_sequence(self) -> None:
        robot = MockRobot()
        robot.start(test_command(), now=0.0)
        expected_states = [
            (0.10, RobotExecutionState.MOVE_PREGRASP),
            (0.71, RobotExecutionState.DESCEND_PICK),
            (1.21, RobotExecutionState.CLOSE_GRIPPER),
            (1.61, RobotExecutionState.LIFT_OBJECT),
            (2.11, RobotExecutionState.MOVE_PREPLACE),
            (2.91, RobotExecutionState.DESCEND_PLACE),
            (3.41, RobotExecutionState.OPEN_GRIPPER),
            (3.81, RobotExecutionState.RETREAT),
            (4.31, RobotExecutionState.DONE),
        ]
        for now, expected in expected_states:
            self.assertEqual(robot.update(now).state, expected)

        status = robot.status(now=4.31)
        self.assertFalse(status.holding_object)
        self.assertEqual(status.object_board_xy, (3.5, 0.5))
        self.assertAlmostEqual(status.pose.x, 3.5)
        self.assertAlmostEqual(status.pose.y, 0.5)
        self.assertAlmostEqual(status.pose.z, 1.0)

    def test_gripper_closes_after_close_state_and_opens_at_destination(self) -> None:
        robot = MockRobot()
        robot.start(test_command(), now=0.0)
        self.assertFalse(robot.update(1.59).holding_object)
        holding = robot.update(1.61)
        self.assertTrue(holding.holding_object)
        self.assertEqual(holding.object_board_xy, (holding.pose.x, holding.pose.y))
        self.assertTrue(robot.update(3.79).holding_object)
        placed = robot.update(3.81)
        self.assertFalse(placed.holding_object)
        self.assertEqual(placed.object_board_xy, (3.5, 0.5))

    def test_cancel_uses_safe_retreat_and_keeps_held_object(self) -> None:
        robot = MockRobot()
        robot.start(test_command(), now=0.0)
        robot.update(1.7)
        self.assertTrue(robot.holding_object)
        self.assertTrue(robot.cancel(now=1.7))
        self.assertEqual(robot.state, RobotExecutionState.SAFE_RETREAT)
        status = robot.update(2.21)
        self.assertEqual(status.state, RobotExecutionState.CANCELLED)
        self.assertTrue(status.holding_object)
        self.assertAlmostEqual(status.pose.z, 1.0)

    def test_failure_injection_stops_sequence(self) -> None:
        robot = MockRobot()
        robot.start(test_command(), now=0.0)
        self.assertTrue(robot.inject_failure("test failure", now=0.5))
        status = robot.status(now=0.5)
        self.assertEqual(status.state, RobotExecutionState.FAILED)
        self.assertEqual(status.error, "test failure")
        self.assertFalse(robot.active)

    def test_rejects_second_command_while_busy(self) -> None:
        robot = MockRobot()
        robot.start(test_command(), now=0.0)
        with self.assertRaises(RuntimeError):
            robot.start(test_command(), now=0.1)


if __name__ == "__main__":
    unittest.main()