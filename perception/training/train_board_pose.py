from __future__ import annotations

import argparse
from pathlib import Path

from .common import require_cuda, save_training_summary, write_dataset_yaml


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Train board pose with four corners")
    parser.add_argument("--dataset", type=Path, default=Path("data/synthetic_smoke"))
    parser.add_argument("--model", default="yolo11n-pose.pt")
    parser.add_argument("--epochs", type=int, default=3)
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--batch", type=int, default=2)
    parser.add_argument("--device", default="0")
    parser.add_argument("--workers", type=int, default=0)
    parser.add_argument("--patience", type=int, default=15)
    parser.add_argument("--name", default="board_smoke")
    parser.add_argument("--project", type=Path, default=Path("runs/phase1"))
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    require_cuda(args.device)
    try:
        from ultralytics import YOLO
    except ImportError as exc:
        raise RuntimeError(
            "Install requirements-perception.txt before training"
        ) from exc

    data_yaml = write_dataset_yaml(args.dataset, "board")
    model = YOLO(args.model)
    train_arguments = {
        "data": str(data_yaml),
        "epochs": args.epochs,
        "imgsz": args.imgsz,
        "batch": args.batch,
        "device": args.device,
        "workers": args.workers,
        "patience": args.patience,
        "project": str(args.project),
        "name": args.name,
        "mosaic": 0.0,
        "fliplr": 0.0,
        "flipud": 0.0,
        "seed": 100,
        "deterministic": True,
    }
    result = model.train(**train_arguments)
    save_training_summary(
        result,
        args.project / args.name / "training_summary.json",
        train_arguments,
    )


if __name__ == "__main__":
    main()
