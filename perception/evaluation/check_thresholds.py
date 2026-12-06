from __future__ import annotations

import argparse
import json
from pathlib import Path

MINIMUMS = {
    "board_detection_rate": 0.95,
    "grid_generation_success_rate": 1.0,
    "occupancy_cell_accuracy": 0.98,
    "occupancy_recall": 0.95,
}
MAXIMUMS = {"mean_corner_error_in_square_units": 0.10}


def check_metrics(metrics_path: Path) -> tuple[bool, list[str]]:
    report = json.loads(metrics_path.read_text(encoding="utf-8"))
    summary = report["summary"]
    failures = []
    for name, threshold in MINIMUMS.items():
        value = float(summary[name])
        if value < threshold:
            failures.append(f"{name}: {value:.4f} < required {threshold:.4f}")
    for name, threshold in MAXIMUMS.items():
        value = float(summary[name])
        if value > threshold:
            failures.append(f"{name}: {value:.4f} > allowed {threshold:.4f}")
    return not failures, failures


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Check Phase 1 acceptance thresholds")
    parser.add_argument("--metrics", type=Path, required=True)
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    passed, failures = check_metrics(args.metrics)
    if passed:
        print("PHASE 1 PASS")
        return
    print("PHASE 1 FAIL")
    for failure in failures:
        print(f"- {failure}")
    raise SystemExit(1)


if __name__ == "__main__":
    main()
