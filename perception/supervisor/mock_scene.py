from __future__ import annotations

from dataclasses import replace

import numpy as np

from perception.interaction.models import (
    PhysicalObject,
    PickPlaceCommand,
    SquareObject,
)


class MockScene:
    """Mutable symbolic scene used to imitate post-action perception."""

    def __init__(
        self,
        physical_objects: list[PhysicalObject],
        square_objects: dict[str, SquareObject],
    ) -> None:
        self.physical_objects = list(physical_objects)
        self.square_objects = dict(square_objects)
        self.version = 1
        self.validate()

    @property
    def occupancy(self) -> dict[str, str]:
        return {
            square_id: square.occupied_by
            for square_id, square in self.square_objects.items()
            if square.occupied_by is not None
        }

    def validate(self) -> None:
        if len(self.square_objects) != 64:
            raise ValueError("MockScene requires exactly 64 SquareObjects")
        object_ids = [physical.object_id for physical in self.physical_objects]
        if len(object_ids) != len(set(object_ids)):
            raise ValueError("PhysicalObject IDs must be unique")
        known_ids = set(object_ids)
        for square in self.square_objects.values():
            if square.occupied_by is not None and square.occupied_by not in known_ids:
                raise ValueError(
                    f"Square {square.square_id} references unknown object "
                    f"{square.occupied_by}"
                )

    def apply_successful_move(self, command: PickPlaceCommand) -> None:
        destination = self.square_objects.get(command.destination_square_id)
        if destination is None:
            raise ValueError(f"Unknown destination {command.destination_square_id}")
        if destination.occupied:
            raise ValueError(f"Destination {destination.square_id} is occupied")

        source_index = next(
            (
                index
                for index, physical in enumerate(self.physical_objects)
                if physical.object_id == command.source_object_id
            ),
            None,
        )
        if source_index is None:
            raise ValueError(f"Unknown source object {command.source_object_id}")
        source = self.physical_objects[source_index]
        if source.square_id != command.source_square_id:
            raise ValueError("Source object no longer occupies its selected square")

        destination_center = np.asarray(destination.image_center, dtype=np.float32)
        source_center = np.asarray(source.image_center, dtype=np.float32)
        translated_polygon = source.polygon + (destination_center - source_center)
        moved = replace(
            source,
            polygon=translated_polygon,
            image_center=destination.image_center,
            board_xy=destination.board_center,
            square_id=destination.square_id,
        )
        self.physical_objects[source_index] = moved

        occupied_by = {
            physical.square_id: physical.object_id
            for physical in self.physical_objects
            if physical.square_id is not None
        }
        self.square_objects = {
            square_id: replace(square, occupied_by=occupied_by.get(square_id))
            for square_id, square in self.square_objects.items()
        }
        self.version += 1
        self.validate()

    def verify_move(self, command: PickPlaceCommand) -> tuple[bool, str]:
        if command.source_square_id is None:
            return False, "source square is unknown"
        source = self.square_objects.get(command.source_square_id)
        destination = self.square_objects.get(command.destination_square_id)
        if source is None or destination is None:
            return False, "source or destination square is missing"
        if source.occupied:
            return False, f"source square {source.square_id} is still occupied"
        if destination.occupied_by != command.source_object_id:
            return False, (
                f"destination {destination.square_id} does not contain "
                f"{command.source_object_id}"
            )
        return True, "source empty and destination occupied"