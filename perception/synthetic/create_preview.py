from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import cv2
import numpy as np

COLORS = [(255, 210, 0), (0, 210, 255), (210, 0, 255), (0, 220, 70)]


def _load_metadata(path: Path) -> dict[str, dict]:
    with path.open("r", encoding="utf-8") as file:
        return {record["image_name"]: record for record in map(json.loads, file)}


def _draw_grid(image: np.ndarray, corners: np.ndarray) -> None:
    board_points = np.float32([[0, 0], [8, 0], [8, 8], [0, 8]])
    transform = cv2.getPerspectiveTransform(board_points, corners.astype(np.float32))
    vertical = []
    horizontal = []
    for index in range(9):
        vertical.extend([[index, 0], [index, 8]])
        horizontal.extend([[0, index], [8, index]])
    for points in (vertical, horizontal):
        projected = cv2.perspectiveTransform(
            np.asarray(points, dtype=np.float32).reshape(1, -1, 2), transform
        )[0]
        for start in range(0, len(projected), 2):
            p0, p1 = np.rint(projected[start : start + 2]).astype(int)
            cv2.line(image, tuple(p0), tuple(p1), (80, 220, 80), 1, cv2.LINE_AA)


def annotated_image(dataset: Path, split: str, image_name: str) -> np.ndarray:
    image_path = dataset / "piece" / "images" / split / image_name
    image = cv2.imread(str(image_path))
    if image is None:
        raise FileNotFoundError(image_path)
    height, width = image.shape[:2]
    metadata = _load_metadata(dataset / "metadata" / f"{split}.jsonl")[image_name]
    piece_label = dataset / "piece" / "labels" / split / f"{Path(image_name).stem}.txt"
    for index, line in enumerate(piece_label.read_text(encoding="utf-8").splitlines()):
        values = np.asarray(
            [float(value) for value in line.split()[1:]], dtype=np.float32
        )
        polygon = values.reshape(-1, 2) * np.float32([width, height])
        cv2.polylines(
            image,
            [np.rint(polygon).astype(np.int32)],
            True,
            COLORS[index % len(COLORS)],
            2,
            cv2.LINE_AA,
        )

    corners = np.asarray(metadata["board_corners_xy"], dtype=np.float32)
    _draw_grid(image, corners)
    for index, (name, corner) in enumerate(zip(metadata["corner_order"], corners)):
        point = tuple(np.rint(corner).astype(int))
        cv2.circle(image, point, 6, COLORS[index], -1, cv2.LINE_AA)
        cv2.putText(
            image,
            name,
            (point[0] + 7, point[1] - 7),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            COLORS[index],
            2,
            cv2.LINE_AA,
        )
    cv2.rectangle(image, (0, 0), (width, 30), (20, 20, 20), -1)
    cv2.putText(
        image,
        f"GT | pieces={len(metadata['objects'])} | occupied={','.join(metadata['occupied_squares']) or 'none'}",
        (8, 21),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.5,
        (255, 255, 255),
        1,
        cv2.LINE_AA,
    )
    return image


def create_preview(
    dataset: Path, output: Path, split: str = "train", count: int = 16
) -> Path:
    image_paths = sorted((dataset / "piece" / "images" / split).glob("*.jpg"))[:count]
    if not image_paths:
        raise FileNotFoundError(f"No images in {dataset}/piece/images/{split}")
    tiles = [annotated_image(dataset, split, path.name) for path in image_paths]
    tile_width = 480
    tile_height = round(tiles[0].shape[0] * tile_width / tiles[0].shape[1])
    tiles = [cv2.resize(tile, (tile_width, tile_height)) for tile in tiles]
    columns = min(4, len(tiles))
    rows = math.ceil(len(tiles) / columns)
    canvas = np.full((rows * tile_height, columns * tile_width, 3), 28, dtype=np.uint8)
    for index, tile in enumerate(tiles):
        row, column = divmod(index, columns)
        canvas[
            row * tile_height : (row + 1) * tile_height,
            column * tile_width : (column + 1) * tile_width,
        ] = tile
    output.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(output), canvas):
        raise RuntimeError(f"Failed to write {output}")
    return output


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Create GT preview montage")
    parser.add_argument("--dataset", type=Path, default=Path("data/synthetic_smoke"))
    parser.add_argument("--split", default="train", choices=["train", "val", "test"])
    parser.add_argument("--count", type=int, default=16)
    parser.add_argument(
        "--output", type=Path, default=Path("results/phase1/ground_truth_preview.jpg")
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    output = create_preview(args.dataset, args.output, args.split, args.count)
    print(f"Preview written: {output.resolve()}")


if __name__ == "__main__":
    main()
