from __future__ import annotations

import os
import shutil
from collections.abc import Iterable
from pathlib import Path

import cv2
import numpy as np


def mask_to_polygon(mask: np.ndarray, epsilon_px: float = 1.5) -> np.ndarray | None:
    """Convert a binary instance mask to its largest exterior polygon."""
    contours, _ = cv2.findContours(
        mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
    )
    if not contours:
        return None
    contour = max(contours, key=cv2.contourArea)
    if cv2.contourArea(contour) < 4:
        return None
    polygon = cv2.approxPolyDP(contour, epsilon_px, True).reshape(-1, 2)
    return polygon.astype(np.float32) if len(polygon) >= 3 else None


def normalized_polygon(polygon: np.ndarray, width: int, height: int) -> np.ndarray:
    scale = np.float32([width, height])
    return np.clip(polygon.astype(np.float32) / scale, 0.0, 1.0)


def segmentation_line(polygon: np.ndarray, width: int, height: int) -> str:
    points = normalized_polygon(polygon, width, height).reshape(-1)
    return "0 " + " ".join(f"{value:.6f}" for value in points)


def pose_line(corners: np.ndarray, width: int, height: int) -> str:
    """Create one Ultralytics pose row for a1, h1, h8, a8."""
    corners = corners.astype(np.float32)
    x_min, y_min = corners.min(axis=0)
    x_max, y_max = corners.max(axis=0)
    bbox = np.float32(
        [
            (x_min + x_max) / (2 * width),
            (y_min + y_max) / (2 * height),
            (x_max - x_min) / width,
            (y_max - y_min) / height,
        ]
    )
    keypoints = []
    for x, y in corners:
        keypoints.extend([x / width, y / height, 2.0])
    values = np.concatenate([bbox, np.asarray(keypoints, dtype=np.float32)])
    return "0 " + " ".join(f"{value:.6f}" for value in values)


def write_lines(path: Path, lines: Iterable[str]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    text = "\n".join(lines)
    path.write_text(text + ("\n" if text else ""), encoding="utf-8")


def link_or_copy(source: Path, destination: Path) -> None:
    """Reuse one generated JPEG for both YOLO tasks when hard links are available."""
    destination.parent.mkdir(parents=True, exist_ok=True)
    if destination.exists():
        destination.unlink()
    try:
        os.link(source, destination)
    except OSError:
        shutil.copy2(source, destination)
