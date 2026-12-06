from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import yaml


def require_cuda(device: str) -> None:
    if str(device).lower() in {"cpu", "mps"}:
        return
    import torch

    if not torch.cuda.is_available():
        raise RuntimeError(
            "CUDA GPU was requested but torch.cuda.is_available() is False. "
            "Fix the PyTorch CUDA installation before training."
        )
    print(f"CUDA device: {torch.cuda.get_device_name(0)}")


def write_dataset_yaml(dataset_root: Path, task: str) -> Path:
    dataset_root = dataset_root.resolve()
    task_root = dataset_root / task
    required = [task_root / "images" / split for split in ("train", "val", "test")]
    if not all(path.exists() for path in required):
        raise FileNotFoundError(
            f"Dataset is incomplete under {task_root}; generate it before training"
        )
    content: dict[str, Any] = {
        "path": str(task_root),
        "train": "images/train",
        "val": "images/val",
        "test": "images/test",
        "names": {0: "piece" if task == "piece" else "board"},
    }
    if task == "board":
        content["kpt_shape"] = [4, 3]
        content["flip_idx"] = [1, 0, 3, 2]
    output = dataset_root / f"{task}_dataset.yaml"
    with output.open("w", encoding="utf-8") as file:
        yaml.safe_dump(content, file, sort_keys=False)
    return output


def save_training_summary(result: Any, path: Path, arguments: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    summary: dict[str, Any] = {"arguments": arguments}
    save_dir = getattr(result, "save_dir", None)
    if save_dir is not None:
        summary["save_dir"] = str(save_dir)
    results_dict = getattr(result, "results_dict", None)
    if results_dict:
        summary["results"] = {
            str(key): float(value) if hasattr(value, "__float__") else value
            for key, value in results_dict.items()
        }
    path.write_text(json.dumps(summary, indent=2), encoding="utf-8")
