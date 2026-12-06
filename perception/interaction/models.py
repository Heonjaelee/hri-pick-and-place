from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np


def _point_tuple(point: np.ndarray | tuple[float, float]) -> tuple[float, float]:
    values = np.asarray(point, dtype=np.float32).reshape(2)
    return float(values[0]), float(values[1])


@dataclass(frozen=True)
class PhysicalObject:
    """A detected, graspable piece in the camera image."""

    object_id: str
    polygon: np.ndarray
    image_center: tuple[float, float]
    board_xy: tuple[float, float]
    confidence: float
    square_id: str | None

    def __post_init__(self) -> None:
        polygon = np.asarray(self.polygon, dtype=np.float32)
        if polygon.ndim != 2 or polygon.shape[1] != 2 or len(polygon) < 3:
            raise ValueError("PhysicalObject polygon must have shape (N, 2), N >= 3")
        object.__setattr__(self, "polygon", polygon)
        object.__setattr__(self, "image_center", _point_tuple(self.image_center))
        object.__setattr__(self, "board_xy", _point_tuple(self.board_xy))


@dataclass(frozen=True)
class SquareObject:
    """One virtual destination cell generated from the detected board geometry."""

    square_id: str
    row: int
    column: int
    image_polygon: np.ndarray
    image_center: tuple[float, float]
    board_center: tuple[float, float]
    occupied_by: str | None = None

    def __post_init__(self) -> None:
        polygon = np.asarray(self.image_polygon, dtype=np.float32)
        if polygon.shape != (4, 2):
            raise ValueError("SquareObject image_polygon must have shape (4, 2)")
        object.__setattr__(self, "image_polygon", polygon)
        object.__setattr__(self, "image_center", _point_tuple(self.image_center))
        object.__setattr__(self, "board_center", _point_tuple(self.board_center))

    @property
    def occupied(self) -> bool:
        return self.occupied_by is not None

    @property
    def selectable(self) -> bool:
        return not self.occupied


@dataclass(frozen=True)
class PickPlaceCommand:
    """Phase 2 output. Robot coordinates are added after calibration in Phase 3."""

    command_id: str
    source_object_id: str
    source_square_id: str | None
    source_image_xy: tuple[float, float]
    source_board_xy: tuple[float, float]
    destination_square_id: str
    destination_board_xy: tuple[float, float]
    destination_image_xy: tuple[float, float]
    created_at: float

    def to_dict(self) -> dict[str, Any]:
        return {
            "command_id": self.command_id,
            "source_object_id": self.source_object_id,
            "source_square_id": self.source_square_id,
            "source_image_xy": list(self.source_image_xy),
            "source_board_xy": list(self.source_board_xy),
            "destination_square_id": self.destination_square_id,
            "destination_board_xy": list(self.destination_board_xy),
            "destination_image_xy": list(self.destination_image_xy),
            "created_at": self.created_at,
            "mode": "mock",
        }