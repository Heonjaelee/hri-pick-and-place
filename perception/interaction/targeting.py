from __future__ import annotations

import cv2
import numpy as np

from perception.pipeline.board_geometry import (
    FILES,
    grid_polygons,
    homographies,
    image_point_to_square,
    transform_points,
)
from perception.pipeline.occupancy import polygon_centroid

from .models import PhysicalObject, SquareObject


def build_scene_objects(
    piece_polygons: list[np.ndarray],
    board_corners: np.ndarray,
    confidences: list[float] | None = None,
) -> tuple[list[PhysicalObject], dict[str, SquareObject]]:
    """Create detected PhysicalObjects and the 64 virtual SquareObjects."""

    if confidences is None:
        confidences = [1.0] * len(piece_polygons)
    if len(confidences) != len(piece_polygons):
        raise ValueError("confidences and piece_polygons must have the same length")

    image_to_board, _ = homographies(board_corners)
    detected: list[
        tuple[
            np.ndarray,
            tuple[float, float],
            tuple[float, float],
            float,
            str | None,
        ]
    ] = []
    for polygon, confidence in zip(piece_polygons, confidences):
        polygon = np.asarray(polygon, dtype=np.float32)
        center = polygon_centroid(polygon)
        if center is None:
            continue
        board_point = transform_points(
            np.asarray([center], dtype=np.float32), image_to_board
        )[0]
        detected.append(
            (
                polygon,
                center,
                (float(board_point[0]), float(board_point[1])),
                float(confidence),
                image_point_to_square(center, board_corners),
            )
        )

    # Stable IDs make repeated tests and command logs easy to compare.
    detected.sort(key=lambda item: (item[1][1], item[1][0]))
    physical_objects = [
        PhysicalObject(
            object_id=f"piece_{index:02d}",
            polygon=polygon,
            image_center=center,
            board_xy=board_xy,
            confidence=confidence,
            square_id=square_id,
        )
        for index, (polygon, center, board_xy, confidence, square_id) in enumerate(detected)
    ]

    occupied_by: dict[str, str] = {}
    for physical in physical_objects:
        if physical.square_id is not None:
            occupied_by.setdefault(physical.square_id, physical.object_id)

    square_objects: dict[str, SquareObject] = {}
    for square_id, polygon in grid_polygons(board_corners).items():
        column = FILES.index(square_id[0])
        row = int(square_id[1:]) - 1
        square_objects[square_id] = SquareObject(
            square_id=square_id,
            row=row,
            column=column,
            image_polygon=polygon,
            image_center=tuple(np.mean(polygon, axis=0)),
            board_center=(column + 0.5, row + 0.5),
            occupied_by=occupied_by.get(square_id),
        )
    return physical_objects, square_objects


def physical_object_at(
    point_xy: tuple[float, float] | None,
    objects: list[PhysicalObject],
    margin_px: float = 8.0,
) -> PhysicalObject | None:
    """Return the mask hit, allowing a small accessibility margin around it."""

    if point_xy is None:
        return None
    point = (float(point_xy[0]), float(point_xy[1]))
    candidates: list[tuple[float, PhysicalObject]] = []
    for physical in objects:
        distance = cv2.pointPolygonTest(physical.polygon, point, True)
        if distance >= -margin_px:
            candidates.append((float(distance), physical))
    return max(candidates, key=lambda item: item[0])[1] if candidates else None


def square_object_at(
    point_xy: tuple[float, float] | None,
    squares: dict[str, SquareObject],
    selectable_only: bool = True,
) -> SquareObject | None:
    if point_xy is None:
        return None
    point = (float(point_xy[0]), float(point_xy[1]))
    for square in squares.values():
        if selectable_only and not square.selectable:
            continue
        if cv2.pointPolygonTest(square.image_polygon, point, False) >= 0:
            return square
    return None