from __future__ import annotations

import hashlib
import json
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np
import yaml

from perception.evaluation.check_thresholds import check_metrics
from perception.pipeline.board_geometry import (
    grid_polygons,
    image_point_to_square,
    transform_points,
)
from perception.pipeline.occupancy import occupied_squares
from perception.synthetic.create_preview import create_preview
from perception.synthetic.generate_dataset import generate_dataset
from perception.synthetic.scene_generator import generate_scene
from perception.synthetic.validate_dataset import validate_dataset


def test_config(output: Path) -> dict:
    return {
        "seed": 123,
        "output_dir": str(output),
        "overwrite": True,
        "jpeg_quality": 92,
        "splits": {"train": 4, "val": 2, "test": 2},
        "image": {"width": 640, "height": 360},
        "board": {
            "canonical_size_px": 400,
            "scale_range": [0.60, 0.75],
            "rotation_deg_range": [-8.0, 8.0],
            "perspective_strength": 0.06,
            "margin_ratio": 0.04,
        },
        "pieces": {
            "count_range": [1, 6],
            "diameter_ratio_range": [0.36, 0.50],
            "center_jitter_ratio": 0.08,
        },
        "augmentation": {
            "brightness_range": [0.9, 1.1],
            "contrast_range": [0.9, 1.1],
            "noise_sigma_range": [0.0, 3.0],
            "blur_probability": 0.1,
        },
    }


class SyntheticSceneTest(unittest.TestCase):
    def test_scene_is_reproducible_and_labels_match_objects(self):
        config = test_config(Path("unused"))
        first = generate_scene(config, 777)
        second = generate_scene(config, 777)
        self.assertEqual(
            hashlib.sha256(first.image.tobytes()).hexdigest(),
            hashlib.sha256(second.image.tobytes()).hexdigest(),
        )
        self.assertEqual(first.metadata, second.metadata)
        self.assertEqual(len(first.instance_masks), len(first.metadata["objects"]))
        self.assertTrue(
            cv2.isContourConvex(np.rint(first.board_corners).astype(np.int32))
        )

    def test_generated_dataset_passes_validator_and_preview(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            config_path = root / "config.yaml"
            config_path.write_text(
                yaml.safe_dump(test_config(root / "dataset"), sort_keys=False),
                encoding="utf-8",
            )
            dataset = generate_dataset(config_path)
            report = validate_dataset(dataset)
            self.assertTrue(report.valid, report.errors)
            self.assertEqual(report.images_checked, 8)
            preview = create_preview(dataset, root / "preview.jpg", count=4)
            self.assertTrue(preview.exists())
            self.assertIsNotNone(cv2.imread(str(preview)))


class GeometryTest(unittest.TestCase):
    def setUp(self):
        self.corners = np.float32([[90, 40], [550, 60], [525, 330], [105, 315]])

    def test_grid_has_64_named_squares(self):
        polygons = grid_polygons(self.corners)
        self.assertEqual(len(polygons), 64)
        self.assertIn("a1", polygons)
        self.assertIn("h8", polygons)

    def test_board_centers_map_to_expected_squares(self):
        board_to_image = cv2.getPerspectiveTransform(
            np.float32([[0, 0], [8, 0], [8, 8], [0, 8]]), self.corners
        )
        image_points = transform_points(
            np.float32([[0.5, 0.5], [4.5, 3.5], [7.5, 7.5]]), board_to_image
        )
        expected = ["a1", "e4", "h8"]
        actual = [image_point_to_square(point, self.corners) for point in image_points]
        self.assertEqual(actual, expected)

    def test_piece_polygons_produce_occupancy(self):
        polygons = grid_polygons(self.corners)
        occupied, centers = occupied_squares(
            [polygons["b2"], polygons["f6"]], self.corners
        )
        self.assertEqual(occupied, {"b2", "f6"})
        self.assertEqual(len(centers), 2)


class AcceptanceTest(unittest.TestCase):
    def test_threshold_checker_reports_pass_and_failure(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "metrics.json"
            summary = {
                "board_detection_rate": 0.96,
                "grid_generation_success_rate": 1.0,
                "occupancy_cell_accuracy": 0.99,
                "occupancy_recall": 0.97,
                "mean_corner_error_in_square_units": 0.08,
            }
            path.write_text(json.dumps({"summary": summary}), encoding="utf-8")
            passed, failures = check_metrics(path)
            self.assertTrue(passed)
            self.assertEqual(failures, [])

            summary["occupancy_recall"] = 0.80
            path.write_text(json.dumps({"summary": summary}), encoding="utf-8")
            passed, failures = check_metrics(path)
            self.assertFalse(passed)
            self.assertTrue(any("occupancy_recall" in item for item in failures))


if __name__ == "__main__":
    unittest.main()
