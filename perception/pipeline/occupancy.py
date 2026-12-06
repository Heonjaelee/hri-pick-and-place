from __future__ import annotations

import cv2
import numpy as np

from .board_geometry import image_point_to_square


def polygon_centroid(polygon: np.ndarray) -> tuple[float, float] | None:
    polygon = np.asarray(polygon, dtype=np.float32)
    if polygon.shape[0] < 3:
        return None
    moments = cv2.moments(polygon)
    if abs(moments["m00"]) < 1e-8:
        return None
    return moments["m10"] / moments["m00"], moments["m01"] / moments["m00"]


def occupied_squares(
    piece_polygons: list[np.ndarray], board_corners: np.ndarray
) -> tuple[set[str], list[tuple[float, float]]]:
    occupied: set[str] = set()
    centers: list[tuple[float, float]] = []
    for polygon in piece_polygons:
        center = polygon_centroid(polygon)
        if center is None:
            continue
        centers.append(center)
        square = image_point_to_square(center, board_corners)
        if square is not None:
            occupied.add(square)
    return occupied, centers
