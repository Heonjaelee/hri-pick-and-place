from __future__ import annotations

import argparse
import json
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np


@dataclass
class ValidationReport:
    images_checked: int = 0
    piece_instances_checked: int = 0
    board_labels_checked: int = 0
    errors: list[str] = field(default_factory=list)

    @property
    def valid(self) -> bool:
        return not self.errors


def _load_metadata(path: Path) -> dict[str, dict]:
    records: dict[str, dict] = {}
    with path.open("r", encoding="utf-8") as file:
        for line in file:
            record = json.loads(line)
            records[record["image_name"]] = record
    return records


def _validate_piece_label(
    path: Path, expected_count: int, report: ValidationReport
) -> None:
    lines = [
        line for line in path.read_text(encoding="utf-8").splitlines() if line.strip()
    ]
    if len(lines) != expected_count:
        report.errors.append(
            f"{path}: expected {expected_count} instances, found {len(lines)}"
        )
    for line_number, line in enumerate(lines, start=1):
        tokens = line.split()
        if tokens[0] != "0":
            report.errors.append(f"{path}:{line_number}: class must be 0")
            continue
        try:
            values = np.asarray(
                [float(value) for value in tokens[1:]], dtype=np.float32
            )
        except ValueError:
            report.errors.append(f"{path}:{line_number}: non-numeric coordinate")
            continue
        if len(values) < 6 or len(values) % 2 != 0:
            report.errors.append(f"{path}:{line_number}: invalid polygon length")
            continue
        if np.any(values < 0) or np.any(values > 1):
            report.errors.append(f"{path}:{line_number}: coordinate outside [0, 1]")
        polygon = values.reshape(-1, 2)
        if abs(cv2.contourArea(polygon)) < 1e-8:
            report.errors.append(f"{path}:{line_number}: zero-area polygon")
        report.piece_instances_checked += 1


def _validate_board_label(path: Path, metadata: dict, report: ValidationReport) -> None:
    lines = [
        line for line in path.read_text(encoding="utf-8").splitlines() if line.strip()
    ]
    if len(lines) != 1:
        report.errors.append(f"{path}: expected exactly one board row")
        return
    tokens = lines[0].split()
    if tokens[0] != "0" or len(tokens) != 17:
        report.errors.append(
            f"{path}: expected class + 4 bbox values + 4x3 keypoint values"
        )
        return
    try:
        values = np.asarray([float(value) for value in tokens[1:]], dtype=np.float32)
    except ValueError:
        report.errors.append(f"{path}: non-numeric pose value")
        return
    bbox = values[:4]
    keypoints = values[4:].reshape(4, 3)
    if np.any(bbox <= 0) or np.any(bbox > 1):
        report.errors.append(f"{path}: invalid normalized board bbox")
    if np.any(keypoints[:, :2] < 0) or np.any(keypoints[:, :2] > 1):
        report.errors.append(f"{path}: keypoint coordinate outside [0, 1]")
    if not np.all(keypoints[:, 2] == 2):
        report.errors.append(f"{path}: all four visible corners must use visibility=2")

    width = float(metadata["image_width"])
    height = float(metadata["image_height"])
    expected = np.asarray(metadata["board_corners_xy"], dtype=np.float32)
    actual = keypoints[:, :2] * np.float32([width, height])
    if not np.allclose(actual, expected, atol=0.002 * max(width, height)):
        report.errors.append(f"{path}: pose keypoint order/value differs from metadata")
    if not cv2.isContourConvex(np.rint(actual).astype(np.int32)):
        report.errors.append(
            f"{path}: board keypoints do not form a convex quadrilateral"
        )
    report.board_labels_checked += 1


def validate_dataset(root: Path) -> ValidationReport:
    report = ValidationReport()
    for split in ("train", "val", "test"):
        metadata_path = root / "metadata" / f"{split}.jsonl"
        if not metadata_path.exists():
            report.errors.append(f"Missing {metadata_path}")
            continue
        metadata = _load_metadata(metadata_path)
        piece_images = sorted((root / "piece" / "images" / split).glob("*.jpg"))
        board_images = sorted((root / "board" / "images" / split).glob("*.jpg"))
        if {path.name for path in piece_images} != {path.name for path in board_images}:
            report.errors.append(f"{split}: piece and board image sets differ")
        if {path.name for path in piece_images} != set(metadata):
            report.errors.append(f"{split}: image and metadata sets differ")

        for image_path in piece_images:
            record = metadata.get(image_path.name)
            if record is None:
                continue
            if cv2.imread(str(image_path)) is None:
                report.errors.append(f"Unreadable image: {image_path}")
                continue
            stem = image_path.stem
            piece_label = root / "piece" / "labels" / split / f"{stem}.txt"
            board_label = root / "board" / "labels" / split / f"{stem}.txt"
            if not piece_label.exists():
                report.errors.append(f"Missing {piece_label}")
            else:
                _validate_piece_label(piece_label, len(record["objects"]), report)
            if not board_label.exists():
                report.errors.append(f"Missing {board_label}")
            else:
                _validate_board_label(board_label, record, report)
            report.images_checked += 1
    return report


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Validate generated YOLO labels")
    parser.add_argument("--dataset", type=Path, default=Path("data/synthetic_smoke"))
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    report = validate_dataset(args.dataset)
    print(
        json.dumps(
            {
                "valid": report.valid,
                "images_checked": report.images_checked,
                "piece_instances_checked": report.piece_instances_checked,
                "board_labels_checked": report.board_labels_checked,
                "errors": report.errors,
            },
            indent=2,
            ensure_ascii=False,
        )
    )
    if not report.valid:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
