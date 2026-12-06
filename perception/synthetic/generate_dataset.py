from __future__ import annotations

import argparse
import json
import shutil
from pathlib import Path

import cv2
import yaml
from tqdm import tqdm

from .labels import (
    link_or_copy,
    mask_to_polygon,
    pose_line,
    segmentation_line,
    write_lines,
)
from .scene_generator import generate_scene

SPLIT_SEED_OFFSET = {"train": 0, "val": 1_000_000, "test": 2_000_000}


def load_config(path: Path) -> dict:
    with path.open("r", encoding="utf-8") as file:
        return yaml.safe_load(file)


def generate_dataset(config_path: Path, output_override: Path | None = None) -> Path:
    config = load_config(config_path)
    output = output_override or Path(config["output_dir"])
    if output.exists():
        if not bool(config.get("overwrite", False)):
            raise FileExistsError(
                f"{output} already exists. Set overwrite: true or choose another output."
            )
        shutil.rmtree(output)
    output.mkdir(parents=True)

    base_seed = int(config["seed"])
    for split, count in config["splits"].items():
        metadata_path = output / "metadata" / f"{split}.jsonl"
        metadata_path.parent.mkdir(parents=True, exist_ok=True)
        metadata_records: list[str] = []
        for index in tqdm(range(int(count)), desc=f"generate {split}"):
            seed = base_seed + SPLIT_SEED_OFFSET[split] + index
            scene = generate_scene(config, seed)
            stem = f"scene_{index:06d}"
            shared_image = output / "shared" / "images" / split / f"{stem}.jpg"
            shared_image.parent.mkdir(parents=True, exist_ok=True)
            if not cv2.imwrite(
                str(shared_image),
                scene.image,
                [cv2.IMWRITE_JPEG_QUALITY, int(config["jpeg_quality"])],
            ):
                raise RuntimeError(f"Failed to write {shared_image}")

            piece_image = output / "piece" / "images" / split / shared_image.name
            board_image = output / "board" / "images" / split / shared_image.name
            link_or_copy(shared_image, piece_image)
            link_or_copy(shared_image, board_image)

            height, width = scene.image.shape[:2]
            segment_lines = []
            for mask in scene.instance_masks:
                polygon = mask_to_polygon(mask)
                if polygon is not None:
                    segment_lines.append(segmentation_line(polygon, width, height))
            write_lines(
                output / "piece" / "labels" / split / f"{stem}.txt",
                segment_lines,
            )
            write_lines(
                output / "board" / "labels" / split / f"{stem}.txt",
                [pose_line(scene.board_corners, width, height)],
            )
            scene.metadata["image_name"] = shared_image.name
            metadata_records.append(json.dumps(scene.metadata, ensure_ascii=False))

        # One atomic replacement prevents a killed generation process from leaving
        # a metadata file that silently contains only a prefix of the split.
        temporary_metadata = metadata_path.with_suffix(".jsonl.tmp")
        temporary_metadata.write_text(
            "\n".join(metadata_records) + "\n", encoding="utf-8"
        )
        temporary_metadata.replace(metadata_path)

    resolved_config = output / "generation_config.yaml"
    with resolved_config.open("w", encoding="utf-8") as file:
        yaml.safe_dump(config, file, sort_keys=False, allow_unicode=True)
    return output


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Generate synthetic YOLO datasets")
    parser.add_argument(
        "--config", type=Path, default=Path("perception/configs/synthetic_smoke.yaml")
    )
    parser.add_argument("--output", type=Path)
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    output = generate_dataset(args.config, args.output)
    print(f"Dataset generated: {output.resolve()}")


if __name__ == "__main__":
    main()
