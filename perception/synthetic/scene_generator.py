from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import cv2
import numpy as np

from .labels import mask_to_polygon

CORNER_NAMES = ("a1", "h1", "h8", "a8")
SQUARE_FILES = "abcdefgh"


@dataclass
class GeneratedScene:
    image: np.ndarray
    board_corners: np.ndarray
    instance_masks: list[np.ndarray]
    metadata: dict[str, Any]


def _random_background(rng: np.random.Generator, width: int, height: int) -> np.ndarray:
    base = rng.integers(80, 205, size=3, dtype=np.uint8).astype(np.float32)
    y_gradient = np.linspace(-18, 18, height, dtype=np.float32)[:, None, None]
    x_gradient = np.linspace(-10, 10, width, dtype=np.float32)[None, :, None]
    image = np.ones((height, width, 3), dtype=np.float32) * base
    image += y_gradient + x_gradient
    image += rng.normal(0, 3.0, image.shape).astype(np.float32)
    image = np.clip(image, 0, 255).astype(np.uint8)

    # Subtle table-like seams and grain. They are deliberately low contrast.
    for _ in range(int(rng.integers(3, 8))):
        y = int(rng.integers(0, height))
        delta = int(rng.integers(-20, 21))
        color = tuple(int(np.clip(int(v) + delta, 0, 255)) for v in base)
        cv2.line(image, (0, y), (width - 1, y), color, int(rng.integers(1, 4)))
    return image


def _sample_board_corners(
    rng: np.random.Generator,
    width: int,
    height: int,
    scale_range: tuple[float, float],
    rotation_range: tuple[float, float],
    perspective_strength: float,
    margin_ratio: float,
) -> np.ndarray:
    margin = margin_ratio * min(width, height)
    min_dimension = min(width, height)
    for _ in range(100):
        size = float(rng.uniform(*scale_range)) * min_dimension
        half = size / 2
        angle = np.deg2rad(float(rng.uniform(*rotation_range)))
        rotation = np.float32(
            [[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]]
        )
        square = np.float32(
            [[-half, -half], [half, -half], [half, half], [-half, half]]
        )
        square = square @ rotation.T
        jitter = rng.uniform(-1, 1, size=(4, 2)).astype(np.float32)
        jitter *= perspective_strength * size
        center = np.float32(
            [
                width / 2 + rng.uniform(-0.08, 0.08) * width,
                height / 2 + rng.uniform(-0.08, 0.08) * height,
            ]
        )
        corners = square + jitter + center
        if (
            np.all(corners[:, 0] >= margin)
            and np.all(corners[:, 0] <= width - margin)
            and np.all(corners[:, 1] >= margin)
            and np.all(corners[:, 1] <= height - margin)
            and cv2.isContourConvex(np.rint(corners).astype(np.int32))
            and abs(cv2.contourArea(corners)) > size * size * 0.55
        ):
            return corners.astype(np.float32)
    raise RuntimeError("Could not sample a valid in-frame board after 100 attempts")


def _board_texture(rng: np.random.Generator, size: int) -> np.ndarray:
    cell = size // 8
    board = np.zeros((size, size, 3), dtype=np.uint8)
    light = rng.integers([175, 170, 145], [241, 237, 222]).astype(np.uint8)
    dark = rng.integers([50, 55, 45], [155, 145, 125]).astype(np.uint8)
    for row in range(8):
        for column in range(8):
            color = light if (row + column) % 2 == 0 else dark
            x0, y0 = column * cell, row * cell
            x1 = size if column == 7 else (column + 1) * cell
            y1 = size if row == 7 else (row + 1) * cell
            cv2.rectangle(board, (x0, y0), (x1, y1), tuple(int(v) for v in color), -1)

    noise = rng.normal(0, 2.5, board.shape).astype(np.float32)
    board = np.clip(board.astype(np.float32) + noise, 0, 255).astype(np.uint8)
    line_color = tuple(int(v) for v in rng.integers(40, 100, size=3))
    for index in range(9):
        position = min(index * cell, size - 1)
        cv2.line(board, (position, 0), (position, size - 1), line_color, 1)
        cv2.line(board, (0, position), (size - 1, position), line_color, 1)

    # Orientation marker at a1, which is canonical top-left by project convention.
    marker = max(10, cell // 4)
    cv2.fillConvexPoly(
        board,
        np.int32([[3, 3], [3 + marker, 3], [3, 3 + marker]]),
        (20, 20, 235),
    )
    return board


def _draw_piece(
    board: np.ndarray,
    mask: np.ndarray,
    center: tuple[int, int],
    radius: int,
    rng: np.random.Generator,
) -> None:
    x, y = center
    shadow_offset = max(2, radius // 6)
    cv2.circle(
        board,
        (x + shadow_offset, y + shadow_offset),
        int(radius * 1.05),
        (25, 25, 25),
        -1,
        cv2.LINE_AA,
    )
    base_color = tuple(int(v) for v in rng.integers([35, 35, 35], [215, 215, 215]))
    highlight = tuple(min(255, value + 45) for value in base_color)
    cv2.circle(board, center, radius, base_color, -1, cv2.LINE_AA)
    cv2.circle(board, center, max(3, int(radius * 0.52)), highlight, -1, cv2.LINE_AA)
    cv2.circle(board, center, radius, (25, 25, 25), max(1, radius // 10), cv2.LINE_AA)
    cv2.circle(mask, center, radius, 255, -1)


def _apply_image_effects(
    image: np.ndarray, rng: np.random.Generator, config: dict[str, Any]
) -> np.ndarray:
    brightness = float(rng.uniform(*config["brightness_range"]))
    contrast = float(rng.uniform(*config["contrast_range"]))
    result = (image.astype(np.float32) - 127.5) * contrast + 127.5
    result *= brightness
    color_gain = rng.uniform(0.92, 1.08, size=(1, 1, 3)).astype(np.float32)
    result *= color_gain
    noise_sigma = float(rng.uniform(*config["noise_sigma_range"]))
    if noise_sigma > 0:
        result += rng.normal(0, noise_sigma, result.shape).astype(np.float32)
    result = np.clip(result, 0, 255).astype(np.uint8)
    if rng.random() < float(config["blur_probability"]):
        kernel = int(rng.choice([3, 5]))
        result = cv2.GaussianBlur(result, (kernel, kernel), 0)
    return result


def generate_scene(config: dict[str, Any], seed: int) -> GeneratedScene:
    rng = np.random.default_rng(seed)
    width = int(config["image"]["width"])
    height = int(config["image"]["height"])
    canonical_size = int(config["board"]["canonical_size_px"])
    cell = canonical_size // 8

    background = _random_background(rng, width, height)
    corners = _sample_board_corners(
        rng,
        width,
        height,
        tuple(config["board"]["scale_range"]),
        tuple(config["board"]["rotation_deg_range"]),
        float(config["board"]["perspective_strength"]),
        float(config["board"]["margin_ratio"]),
    )
    source_corners = np.float32(
        [
            [0, 0],
            [canonical_size - 1, 0],
            [canonical_size - 1, canonical_size - 1],
            [0, canonical_size - 1],
        ]
    )
    transform = cv2.getPerspectiveTransform(source_corners, corners)

    board = _board_texture(rng, canonical_size)
    occupied_indices = rng.choice(
        64,
        size=int(
            rng.integers(
                config["pieces"]["count_range"][0],
                config["pieces"]["count_range"][1] + 1,
            )
        ),
        replace=False,
    )
    canonical_masks: list[np.ndarray] = []
    object_records: list[dict[str, Any]] = []
    for object_index, square_index in enumerate(
        sorted(int(v) for v in occupied_indices)
    ):
        row, column = divmod(square_index, 8)
        center_jitter = float(config["pieces"]["center_jitter_ratio"]) * cell
        center = (
            int((column + 0.5) * cell + rng.uniform(-center_jitter, center_jitter)),
            int((row + 0.5) * cell + rng.uniform(-center_jitter, center_jitter)),
        )
        diameter_ratio = float(rng.uniform(*config["pieces"]["diameter_ratio_range"]))
        radius = max(4, int(cell * diameter_ratio / 2))
        mask = np.zeros((canonical_size, canonical_size), dtype=np.uint8)
        _draw_piece(board, mask, center, radius, rng)
        canonical_masks.append(mask)
        object_records.append(
            {
                "object_id": f"piece_{object_index}",
                "square_id": f"{SQUARE_FILES[column]}{row + 1}",
                "row": row,
                "column": column,
            }
        )

    board_alpha = np.full((canonical_size, canonical_size), 255, dtype=np.uint8)
    warped_board = cv2.warpPerspective(board, transform, (width, height))
    warped_alpha = cv2.warpPerspective(board_alpha, transform, (width, height))
    alpha = warped_alpha.astype(np.float32)[:, :, None] / 255.0

    # A soft board shadow helps prevent a flat, cut-and-paste appearance.
    shadow = cv2.GaussianBlur(warped_alpha, (0, 0), sigmaX=9)
    shadow_transform = np.float32([[1, 0, 7], [0, 1, 8]])
    shadow = cv2.warpAffine(shadow, shadow_transform, (width, height))
    shadow_strength = (shadow.astype(np.float32) / 255.0 * 0.22)[:, :, None]
    background = np.clip(
        background.astype(np.float32) * (1.0 - shadow_strength), 0, 255
    ).astype(np.uint8)
    image = np.clip(warped_board * alpha + background * (1.0 - alpha), 0, 255).astype(
        np.uint8
    )

    instance_masks: list[np.ndarray] = []
    for record, canonical_mask in zip(object_records, canonical_masks):
        warped_mask = cv2.warpPerspective(
            canonical_mask, transform, (width, height), flags=cv2.INTER_NEAREST
        )
        warped_mask = (warped_mask > 127).astype(np.uint8) * 255
        polygon = mask_to_polygon(warped_mask)
        if polygon is None:
            continue
        moments = cv2.moments(warped_mask)
        center = [moments["m10"] / moments["m00"], moments["m01"] / moments["m00"]]
        record["center_xy"] = [round(float(center[0]), 3), round(float(center[1]), 3)]
        record["polygon_xy"] = np.round(polygon, 3).tolist()
        instance_masks.append(warped_mask)

    image = _apply_image_effects(image, rng, config["augmentation"])
    metadata = {
        "seed": seed,
        "image_width": width,
        "image_height": height,
        "corner_order": list(CORNER_NAMES),
        "board_corners_xy": np.round(corners, 3).tolist(),
        "objects": object_records,
        "occupied_squares": sorted(record["square_id"] for record in object_records),
    }
    return GeneratedScene(image, corners, instance_masks, metadata)
