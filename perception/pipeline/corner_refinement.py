from __future__ import annotations

import cv2
import numpy as np


PATTERN_SIZE = (7, 7)
OUTER_BOARD_CORNERS = np.float32(
    [[0, 0], [8, 0], [8, 8], [0, 8]]
)


def _grid_orientations(points: np.ndarray) -> list[np.ndarray]:
    """체커보드 내부 grid의 가능한 8개 방향을 생성합니다."""
    orientations: list[np.ndarray] = []

    for rotations in range(4):
        rotated = np.rot90(
            points,
            rotations,
            axes=(0, 1),
        ).copy()

        orientations.append(rotated)
        orientations.append(np.fliplr(rotated).copy())

    return orientations


def _outer_corners_from_inner_grid(
    points: np.ndarray,
) -> np.ndarray | None:
    """7×7 내부 교차점으로 체스판 외곽 네 모서리를 복원합니다."""
    rows, columns = points.shape[:2]

    canonical = np.float32(
        [
            [column + 1, row + 1]
            for row in range(rows)
            for column in range(columns)
        ]
    )

    detected = points.reshape(-1, 2).astype(np.float32)

    homography, _ = cv2.findHomography(
        canonical,
        detected,
        method=0,
    )

    if homography is None:
        return None

    if not np.all(np.isfinite(homography)):
        return None

    outer = cv2.perspectiveTransform(
        OUTER_BOARD_CORNERS.reshape(1, -1, 2),
        homography,
    )[0]

    if not np.all(np.isfinite(outer)):
        return None

    return outer.astype(np.float32)


def refine_board_corners(
    image: np.ndarray,
    approximate_corners: np.ndarray,
    max_shift_in_square_units: float = 0.75,
) -> np.ndarray | None:
    """
    YOLO가 검출한 체스판 모서리를 OpenCV 체커보드 검출로 보정합니다.

    approximate_corners 순서:
        a1, h1, h8, a8

    OpenCV는 대칭인 체커보드의 방향을 임의로 결정할 수 있습니다.
    따라서 가능한 8개 방향 중 YOLO 결과에 가장 가까운 방향을 선택합니다.

    보정에 실패하거나 보정 결과가 YOLO 결과에서 지나치게 멀면 None을
    반환합니다. 이 경우 호출 측에서 기존 YOLO 결과를 사용합니다.
    """
    approximate = np.asarray(
        approximate_corners,
        dtype=np.float32,
    )

    if image is None:
        return None

    if approximate.shape != (4, 2):
        return None

    if image.ndim == 3:
        gray = cv2.cvtColor(
            image,
            cv2.COLOR_BGR2GRAY,
        )
    else:
        gray = image

    flags = (
        cv2.CALIB_CB_NORMALIZE_IMAGE
        | cv2.CALIB_CB_EXHAUSTIVE
        | cv2.CALIB_CB_ACCURACY
    )

    found, detected = cv2.findChessboardCornersSB(
        gray,
        PATTERN_SIZE,
        flags=flags,
    )

    if not found:
        return None

    if detected is None or len(detected) != 49:
        return None

    grid = detected.reshape(
        PATTERN_SIZE[1],
        PATTERN_SIZE[0],
        2,
    )

    candidates: list[tuple[float, np.ndarray]] = []

    for orientation in _grid_orientations(grid):
        outer = _outer_corners_from_inner_grid(
            orientation
        )

        if outer is None:
            continue

        error = float(
            np.linalg.norm(
                outer - approximate,
                axis=1,
            ).mean()
        )

        candidates.append((error, outer))

    if not candidates:
        return None

    shift, refined = min(
        candidates,
        key=lambda item: item[0],
    )

    edge_lengths = [
        np.linalg.norm(
            approximate[1] - approximate[0]
        ),
        np.linalg.norm(
            approximate[2] - approximate[3]
        ),
        np.linalg.norm(
            approximate[3] - approximate[0]
        ),
        np.linalg.norm(
            approximate[2] - approximate[1]
        ),
    ]

    square_width = float(
        np.mean(edge_lengths) / 8.0
    )

    if square_width <= 0:
        return None

    if (
        shift
        > max_shift_in_square_units * square_width
    ):
        return None

    contour = np.rint(
        refined
    ).astype(np.int32)

    if not cv2.isContourConvex(contour):
        return None

    return refined