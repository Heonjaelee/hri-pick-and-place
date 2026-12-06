from __future__ import annotations

import cv2
import numpy as np

BOARD_COORDINATE_CORNERS = np.float32([[0, 0], [8, 0], [8, 8], [0, 8]])
FILES = "abcdefgh"


def validate_corners(corners: np.ndarray) -> np.ndarray:
    corners = np.asarray(corners, dtype=np.float32)
    if corners.shape != (4, 2):
        raise ValueError("corners must have shape (4, 2) in a1,h1,h8,a8 order")
    if not np.all(np.isfinite(corners)):
        raise ValueError("corners contain NaN or infinity")
    if not cv2.isContourConvex(np.rint(corners).astype(np.int32)):
        raise ValueError("corners must form a convex quadrilateral")
    if abs(cv2.contourArea(corners)) < 16:
        raise ValueError("board quadrilateral is degenerate")
    return corners


def homographies(corners: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    corners = validate_corners(corners)
    image_to_board = cv2.getPerspectiveTransform(corners, BOARD_COORDINATE_CORNERS)
    board_to_image = cv2.getPerspectiveTransform(BOARD_COORDINATE_CORNERS, corners)
    return image_to_board, board_to_image


def transform_points(points: np.ndarray, transform: np.ndarray) -> np.ndarray:
    points = np.asarray(points, dtype=np.float32).reshape(1, -1, 2)
    return cv2.perspectiveTransform(points, transform)[0]


def grid_polygons(corners: np.ndarray) -> dict[str, np.ndarray]:
    _, board_to_image = homographies(corners)
    polygons: dict[str, np.ndarray] = {}
    for row in range(8):
        for column in range(8):
            board_polygon = np.float32(
                [
                    [column, row],
                    [column + 1, row],
                    [column + 1, row + 1],
                    [column, row + 1],
                ]
            )
            polygons[f"{FILES[column]}{row + 1}"] = transform_points(
                board_polygon, board_to_image
            )
    return polygons


def image_point_to_square(
    point_xy: tuple[float, float] | np.ndarray, corners: np.ndarray
) -> str | None:
    image_to_board, _ = homographies(corners)
    board_point = transform_points(
        np.asarray([point_xy], dtype=np.float32), image_to_board
    )[0]
    x, y = float(board_point[0]), float(board_point[1])
    epsilon = 1e-5
    if x < -epsilon or y < -epsilon or x >= 8 or y >= 8:
        return None
    column = min(7, max(0, int(np.floor(x + epsilon))))
    row = min(7, max(0, int(np.floor(y + epsilon))))
    return f"{FILES[column]}{row + 1}"


def mean_square_width_px(corners: np.ndarray) -> float:
    corners = validate_corners(corners)
    edge_lengths = [
        np.linalg.norm(corners[1] - corners[0]),
        np.linalg.norm(corners[2] - corners[3]),
        np.linalg.norm(corners[3] - corners[0]),
        np.linalg.norm(corners[2] - corners[1]),
    ]
    return float(np.mean(edge_lengths) / 8.0)
