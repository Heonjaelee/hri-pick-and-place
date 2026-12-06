from __future__ import annotations

import argparse
import json
from dataclasses import asdict, dataclass
from pathlib import Path

import cv2
import numpy as np

from perception.pipeline.board_geometry import (
    grid_polygons,
    mean_square_width_px,
)
from perception.pipeline.corner_refinement import (
    refine_board_corners,
)
from perception.pipeline.occupancy import occupied_squares


@dataclass
class RunningMetrics:
    images: int = 0
    board_detected: int = 0
    grid_generated: int = 0
    exact_piece_count: int = 0
    exact_occupancy: int = 0
    occupancy_correct_cells: int = 0
    occupancy_total_cells: int = 0
    occupancy_true_positive: int = 0
    occupancy_false_positive: int = 0
    occupancy_false_negative: int = 0
    corner_error_px_sum: float = 0.0
    corner_error_square_sum: float = 0.0
    corner_error_images: int = 0
    corners_refined: int = 0

    def summary(self) -> dict:
        precision_denominator = (
            self.occupancy_true_positive + self.occupancy_false_positive
        )
        recall_denominator = (
            self.occupancy_true_positive + self.occupancy_false_negative
        )
        return {
            "images": self.images,
            "board_detection_rate": self.board_detected / max(1, self.images),
            "grid_generation_success_rate": self.grid_generated / max(1, self.images),
            "piece_count_exact_accuracy": self.exact_piece_count / max(1, self.images),
            "occupancy_cell_accuracy": self.occupancy_correct_cells
            / max(1, self.occupancy_total_cells),
            "exact_scene_occupancy_accuracy": self.exact_occupancy
            / max(1, self.images),
            "occupancy_precision": self.occupancy_true_positive
            / max(1, precision_denominator),
            "occupancy_recall": self.occupancy_true_positive
            / max(1, recall_denominator),
            "mean_corner_error_px": self.corner_error_px_sum
            / max(1, self.corner_error_images),
            "mean_corner_error_in_square_units": self.corner_error_square_sum
            / max(1, self.corner_error_images),
            "corner_refinement_rate": self.corners_refined
            / max(1, self.images),
        }


def _load_metadata(path: Path) -> dict[str, dict]:
    with path.open("r", encoding="utf-8") as file:
        return {record["image_name"]: record for record in map(json.loads, file)}


def _best_board(result, minimum_confidence: float) -> np.ndarray | None:
    if result.keypoints is None or result.boxes is None or len(result.boxes) == 0:
        return None
    confidences = result.boxes.conf.detach().cpu().numpy()
    index = int(np.argmax(confidences))
    if float(confidences[index]) < minimum_confidence:
        return None
    corners = result.keypoints.xy[index].detach().cpu().numpy().astype(np.float32)
    return corners if corners.shape == (4, 2) else None


def _piece_polygons(result, minimum_confidence: float) -> list[np.ndarray]:
    if result.masks is None or result.boxes is None:
        return []
    confidences = result.boxes.conf.detach().cpu().numpy()
    return [
        np.asarray(polygon, dtype=np.float32)
        for polygon, confidence in zip(result.masks.xy, confidences)
        if float(confidence) >= minimum_confidence and len(polygon) >= 3
    ]


def _draw_overlay(
    image: np.ndarray,
    corners: np.ndarray | None,
    piece_polygons: list[np.ndarray],
    predicted: set[str],
    expected: set[str],
) -> np.ndarray:
    output = image.copy()
    if corners is not None:
        try:
            polygons = grid_polygons(corners)
        except ValueError:
            polygons = {}
        for square_id, polygon in polygons.items():
            if square_id in predicted and square_id in expected:
                color = (40, 210, 40)
            elif square_id in predicted:
                color = (20, 20, 240)
            elif square_id in expected:
                color = (20, 180, 240)
            else:
                color = (130, 130, 130)
            cv2.polylines(
                output,
                [np.rint(polygon).astype(np.int32)],
                True,
                color,
                1,
                cv2.LINE_AA,
            )
        for index, (name, point) in enumerate(zip(("a1", "h1", "h8", "a8"), corners)):
            xy = tuple(np.rint(point).astype(int))
            cv2.circle(output, xy, 5, (255, 100 + 40 * index, 0), -1, cv2.LINE_AA)
            cv2.putText(
                output,
                name,
                (xy[0] + 5, xy[1] - 5),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                (255, 255, 255),
                2,
                cv2.LINE_AA,
            )
    for index, polygon in enumerate(piece_polygons):
        cv2.polylines(
            output,
            [np.rint(polygon).astype(np.int32)],
            True,
            (255, 230, 0),
            2,
            cv2.LINE_AA,
        )
        moments = cv2.moments(polygon)
        if abs(moments["m00"]) > 1e-8:
            center = (
                int(moments["m10"] / moments["m00"]),
                int(moments["m01"] / moments["m00"]),
            )
            cv2.putText(
                output,
                f"piece_{index}",
                center,
                cv2.FONT_HERSHEY_SIMPLEX,
                0.42,
                (255, 230, 0),
                1,
                cv2.LINE_AA,
            )
    status = f"pred={','.join(sorted(predicted)) or 'none'} | gt={','.join(sorted(expected)) or 'none'}"
    cv2.rectangle(output, (0, 0), (output.shape[1], 30), (20, 20, 20), -1)
    cv2.putText(
        output,
        status,
        (8, 21),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.5,
        (255, 255, 255),
        1,
        cv2.LINE_AA,
    )
    return output


def evaluate(
    dataset: Path,
    piece_weights: Path,
    board_weights: Path,
    output: Path,
    confidence: float,
    device: str,
    piece_imgsz: int,
    board_imgsz: int,
    refine_corners: bool,
    save_video: bool,
) -> dict:
    try:
        from ultralytics import YOLO
    except ImportError as exc:
        raise RuntimeError(
            "Install requirements-perception.txt before evaluation"
        ) from exc

    piece_model = YOLO(str(piece_weights))
    board_model = YOLO(str(board_weights))
    metadata = _load_metadata(dataset / "metadata" / "test.jsonl")
    images = sorted((dataset / "piece" / "images" / "test").glob("*.jpg"))
    output.mkdir(parents=True, exist_ok=True)
    failure_dir = output / "failure_cases"
    failure_dir.mkdir(exist_ok=True)
    writer = None
    metrics = RunningMetrics()
    per_image = []

    for image_path in images:
        image = cv2.imread(str(image_path))
        record = metadata[image_path.name]
        expected = set(record["occupied_squares"])
        board_result = board_model.predict(
            image, verbose=False, device=device, imgsz=board_imgsz
        )[0]
        piece_result = piece_model.predict(
            image, verbose=False, device=device, imgsz=piece_imgsz
        )[0]
        corners = _best_board(board_result, confidence)
        if corners is not None and refine_corners:
            refined = refine_board_corners(
                image,
                corners,
            )

            if refined is not None:
                corners = refined
                metrics.corners_refined += 1
        piece_polygons = _piece_polygons(piece_result, confidence)
        predicted: set[str] = set()
        board_error_px = None
        board_error_square = None
        grid_ok = False

        metrics.images += 1
        if corners is not None:
            metrics.board_detected += 1
            expected_corners = np.asarray(record["board_corners_xy"], dtype=np.float32)
            board_error_px = float(
                np.linalg.norm(corners - expected_corners, axis=1).mean()
            )
            board_error_square = board_error_px / mean_square_width_px(expected_corners)
            metrics.corner_error_px_sum += board_error_px
            metrics.corner_error_square_sum += board_error_square
            metrics.corner_error_images += 1
            try:
                predicted, _ = occupied_squares(piece_polygons, corners)
                grid_polygons(corners)
                grid_ok = True
                metrics.grid_generated += 1
            except ValueError:
                predicted = set()

        if len(piece_polygons) == len(record["objects"]):
            metrics.exact_piece_count += 1
        if predicted == expected:
            metrics.exact_occupancy += 1
        all_squares = {f"{file}{rank}" for file in "abcdefgh" for rank in range(1, 9)}
        metrics.occupancy_correct_cells += sum(
            (square in predicted) == (square in expected) for square in all_squares
        )
        metrics.occupancy_total_cells += 64
        metrics.occupancy_true_positive += len(predicted & expected)
        metrics.occupancy_false_positive += len(predicted - expected)
        metrics.occupancy_false_negative += len(expected - predicted)

        overlay = _draw_overlay(image, corners, piece_polygons, predicted, expected)
        failed = (
            not grid_ok
            or predicted != expected
            or len(piece_polygons) != len(record["objects"])
        )
        if failed:
            cv2.imwrite(str(failure_dir / image_path.name), overlay)
        if save_video:
            if writer is None:
                height, width = overlay.shape[:2]
                writer = cv2.VideoWriter(
                    str(output / "prediction_demo.mp4"),
                    cv2.VideoWriter_fourcc(*"mp4v"),
                    3.0,
                    (width, height),
                )
            writer.write(overlay)
        per_image.append(
            {
                "image": image_path.name,
                "expected_occupancy": sorted(expected),
                "predicted_occupancy": sorted(predicted),
                "expected_piece_count": len(record["objects"]),
                "predicted_piece_count": len(piece_polygons),
                "board_detected": corners is not None,
                "grid_generated": grid_ok,
                "corner_error_px": board_error_px,
                "corner_error_in_square_units": board_error_square,
            }
        )

    if writer is not None:
        writer.release()
    report = {
        "summary": metrics.summary(),
        "counts": asdict(metrics),
        "images": per_image,
    }
    (output / "metrics.json").write_text(
        json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8"
    )
    return report


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Evaluate YOLO models as one pipeline")
    parser.add_argument("--dataset", type=Path, required=True)
    parser.add_argument("--piece-weights", type=Path, required=True)
    parser.add_argument("--board-weights", type=Path, required=True)
    parser.add_argument(
        "--output", type=Path, default=Path("results/phase1/evaluation")
    )
    parser.add_argument("--confidence", type=float, default=0.5)
    parser.add_argument("--device", default="0")
    parser.add_argument(
        "--imgsz",
        type=int,
        help="Set both model image sizes together (backward-compatible shortcut).",
    )
    parser.add_argument(
        "--piece-imgsz",
        type=int,
        default=640,
        help="YOLO-Seg inference image size.",
    )
    parser.add_argument(
        "--board-imgsz",
        type=int,
        default=640,
        help="YOLO-Pose inference image size.",
    )
    parser.add_argument(
        "--refine-corners",
        action="store_true",
        help=(
            "Refine YOLO corners with "
            "OpenCV checkerboard intersections."
        ),
    )
    parser.add_argument("--save-video", action="store_true")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    piece_imgsz = args.imgsz if args.imgsz is not None else args.piece_imgsz
    board_imgsz = args.imgsz if args.imgsz is not None else args.board_imgsz
    report = evaluate(
        args.dataset,
        args.piece_weights,
        args.board_weights,
        args.output,
        args.confidence,
        args.device,
        piece_imgsz,
        board_imgsz,
        args.refine_corners,
        args.save_video,
    )
    print(json.dumps(report["summary"], indent=2))


if __name__ == "__main__":
    main()