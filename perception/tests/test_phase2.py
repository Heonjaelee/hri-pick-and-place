from __future__ import annotations

import unittest

import numpy as np

from perception.pipeline.board_geometry import grid_polygons
from perception.interaction.state_machine import InteractionState, PickPlaceStateMachine
from perception.interaction.targeting import (
    build_scene_objects,
    physical_object_at,
    square_object_at,
)


class Phase2InteractionTest(unittest.TestCase):
    def setUp(self) -> None:
        self.corners = np.float32([[80, 40], [560, 40], [560, 520], [80, 520]])
        grid = grid_polygons(self.corners)
        self.physical, self.squares = build_scene_objects(
            [grid["b2"], grid["f6"]],
            self.corners,
            [0.95, 0.90],
        )

    def test_builds_physical_and_64_virtual_square_objects(self) -> None:
        self.assertEqual(len(self.physical), 2)
        self.assertEqual(len(self.squares), 64)
        self.assertTrue(self.squares["b2"].occupied)
        self.assertFalse(self.squares["c3"].occupied)
        self.assertFalse(self.squares["b2"].selectable)
        self.assertTrue(self.squares["c3"].selectable)

    def test_hit_tests_masks_and_rejects_occupied_destination(self) -> None:
        source_point = self.squares["b2"].image_center
        empty_point = self.squares["c3"].image_center
        self.assertIsNotNone(physical_object_at(source_point, self.physical))
        self.assertIsNone(square_object_at(source_point, self.squares))
        self.assertEqual(square_object_at(empty_point, self.squares).square_id, "c3")

    def test_full_selection_and_mock_execute(self) -> None:
        machine = PickPlaceStateMachine(
            self.physical,
            self.squares,
            dwell_seconds=0.6,
            minimum_agreement_ratio=0.8,
        )
        source_point = self.squares["b2"].image_center
        for now in (0.0, 0.2, 0.4, 0.61):
            machine.update(source_point, source_point, now)
        self.assertEqual(machine.state, InteractionState.SELECT_DESTINATION)
        self.assertIsNotNone(machine.source)

        destination_point = self.squares["c3"].image_center
        for now in (0.7, 0.9, 1.1, 1.31):
            machine.update(destination_point, destination_point, now)
        self.assertEqual(machine.state, InteractionState.WAIT_EXECUTE)

        command = machine.execute(now=123.0)
        self.assertIsNotNone(command)
        self.assertEqual(command.source_square_id, "b2")
        self.assertEqual(command.destination_square_id, "c3")
        self.assertEqual(command.destination_board_xy, (2.5, 2.5))
        self.assertEqual(command.created_at, 123.0)
        self.assertEqual(machine.state, InteractionState.EXECUTING)
        machine.finish_execution(success=True)
        self.assertEqual(machine.state, InteractionState.COMPLETE)

    def test_low_agreement_does_not_lock(self) -> None:
        machine = PickPlaceStateMachine(
            self.physical,
            self.squares,
            dwell_seconds=0.6,
            minimum_agreement_ratio=0.8,
        )
        first = self.squares["b2"].image_center
        second = self.squares["f6"].image_center
        machine.update(first, first, 0.0)
        machine.update(first, second, 0.2)
        machine.update(first, second, 0.4)
        status = machine.update(first, first, 0.61)
        self.assertEqual(machine.state, InteractionState.SELECT_SOURCE)
        self.assertLess(status.agreement_ratio, 0.8)

    def test_cancel_returns_to_source_selection(self) -> None:
        machine = PickPlaceStateMachine(self.physical, self.squares)
        source_point = self.squares["b2"].image_center
        for now in (0.0, 0.2, 0.4, 0.61):
            machine.update(source_point, source_point, now)
        self.assertEqual(machine.state, InteractionState.SELECT_DESTINATION)
        machine.reset()
        self.assertEqual(machine.state, InteractionState.SELECT_SOURCE)
        self.assertIsNone(machine.source)
        self.assertIsNone(machine.destination)


if __name__ == "__main__":
    unittest.main()