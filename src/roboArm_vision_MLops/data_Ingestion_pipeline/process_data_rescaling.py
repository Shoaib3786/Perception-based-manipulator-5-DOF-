"""Resize indexed RGB–mask pairs while preserving the original aspect ratio."""
import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path
import tempfile

import cv2
import numpy as np
import yaml

from raw_dataAnalysis import (
    COMBINED_NEAR, CONFIG, NEAR_REVIEW, UNKNOWN, annotation_foreground, colorize, unpack,
)


def dimensions(width, height, long_edge):
    scale = long_edge / max(width, height)
    return max(1, round(width * scale)), max(1, round(height * scale))


def valid_binary(mask):
    return (mask is not None and mask.ndim == 2 and mask.dtype == np.uint8
            and cv2.countNonZero(mask) == cv2.countNonZero(cv2.compare(mask, 255, cv2.CMP_EQ)))


def resize_pair(row, output, long_edge):
    image_path, mask_path = Path(row["image"]), Path(row["mask"])
    image_bytes = image_path.read_bytes()
    if row.get("rgb_sha256") and hashlib.sha256(image_bytes).hexdigest() != row["rgb_sha256"]:
        raise ValueError(f"Source RGB checksum differs from manifest: {image_path}")
    image = cv2.imdecode(np.frombuffer(image_bytes, np.uint8), cv2.IMREAD_COLOR)
    annotation = cv2.imread(str(mask_path), cv2.IMREAD_UNCHANGED)
    mask = annotation_foreground(annotation, row)
    if image is None or not valid_binary(mask) or mask.shape != image.shape[:2]:
        raise ValueError(f"Invalid source image–mask pair: {image_path}")
    height, width = mask.shape
    if "width" in row and "height" in row and (width, height) != (row["width"], row["height"]):
        raise ValueError(f"Source dimensions differ from manifest: {image_path}")

    target = dimensions(width, height, long_edge)
    interpolation = cv2.INTER_AREA if max(width, height) >= long_edge else cv2.INTER_LINEAR
    rgb = cv2.resize(image, target, interpolation=interpolation)
    label_path = Path(row["instance_label_map"])
    labels = unpack(annotation if label_path == mask_path else cv2.imread(str(label_path), cv2.IMREAD_UNCHANGED))
    if labels is None or labels.shape[:2] != mask.shape or np.any((labels[:, :, 0] != 0) & (mask == 0)):
        raise ValueError(f"Invalid source instance annotation: {label_path}")
    labels = labels.copy()
    # Preserve the legacy silhouette without giving unclassified foreground an object ID.
    labels[(mask != 0) & (labels[:, :, 0] == 0), 0] = UNKNOWN
    resized = cv2.resize(labels, target, interpolation=cv2.INTER_NEAREST_EXACT)
    image_out = output / "images" / image_path.name
    label_out = output / "instance_labels" / mask_path.name
    if not cv2.imwrite(str(image_out), rgb, [cv2.IMWRITE_JPEG_QUALITY, 95]):
        raise OSError(f"Cannot save {image_out}")
    if not cv2.imwrite(str(label_out), colorize(resized), [cv2.IMWRITE_PNG_COMPRESSION, 3]):
        raise OSError(f"Cannot save {label_out}")

    saved_rgb = cv2.imread(str(image_out), cv2.IMREAD_COLOR)
    saved_labels = unpack(cv2.imread(str(label_out), cv2.IMREAD_UNCHANGED))
    if saved_rgb is None or saved_rgb.shape[:2] != target[::-1] or not np.array_equal(saved_labels, resized):
        raise ValueError(f"Saved pair failed size or ID verification: {image_out}")
    saved_mask = cv2.compare(saved_labels[:, :, 0], 0, cv2.CMP_NE)
    area = cv2.countNonZero(mask)
    if not area:
        return target, None, False
    restored = cv2.resize(saved_mask, (width, height), interpolation=cv2.INTER_NEAREST_EXACT)
    intersection = cv2.countNonZero(cv2.bitwise_and(mask, restored))
    resized_area = cv2.countNonZero(restored)
    return target, intersection / (area + resized_area - intersection), resized_area == 0


def load_index(index):
    with index.open(encoding="utf-8") as stream:
        rows = [json.loads(line) for line in stream if line.strip()]
    names = set()
    for row in rows:
        image, mask = Path(row["image"]), Path(row["mask"])
        if (not image.is_absolute() or not mask.is_absolute() or image.suffix != ".jpg"
                or mask.suffix != ".png" or image.stem != mask.stem or image.name in names):
            raise ValueError(f"Invalid or duplicate paired paths in {index}: {image} / {mask}")
        names.add(image.name)
    return rows


def resize_session(session, long_edge, workers):
    index = session / NEAR_REVIEW / COMBINED_NEAR
    rows = load_index(index)
    if not rows:
        print(f"{session.name}: empty combined index, skipped", flush=True)
        return
    parent = session / "resized_dataset"
    output = parent / str(long_edge)
    parent.mkdir(exist_ok=True)
    if not all(row.get("instance_label_map") for row in rows):
        raise ValueError("Every indexed pair needs an instance label map")
    folders = {"images", "instance_labels"}
    historical_folders = folders | {"annotation_masks", "label_previews"}
    if output.exists():
        entries = {item.name for item in output.iterdir()}
        if (output.is_symlink() or not folders <= entries <= historical_folders
                or any(not item.is_dir() or item.is_symlink() for item in output.iterdir())):
            raise ValueError(f"Unexpected existing output at {output}")
        names_by_type = {field: {Path(row[field]).name for row in rows} for field in ("image", "mask")}
        for folder in output.iterdir():
            expected = names_by_type["image" if folder.name == "images" else "mask"]
            if any(not item.is_file() or item.is_symlink() or item.name not in expected
                   for item in folder.iterdir()):
                raise ValueError(f"Unexpected files in {folder}")

    with tempfile.TemporaryDirectory(prefix=".resizing-", dir=parent) as temporary:
        staging = Path(temporary) / "pairs"
        for folder in folders:
            (staging / folder).mkdir(parents=True)
        sizes = Counter()
        overlaps = []
        vanished = 0
        with ThreadPoolExecutor(max_workers=workers) as pool:
            outcomes = pool.map(lambda row: resize_pair(row, staging, long_edge), rows)
            for index, (target, overlap, missing_foreground) in enumerate(outcomes, 1):
                sizes[f"{target[0]}×{target[1]}"] += 1
                if overlap is not None:
                    overlaps.append(overlap)
                vanished += missing_foreground
                if index % 2000 == 0:
                    print(f"{session.name}: verified {index}/{len(rows)} pairs", flush=True)
        backup = Path(temporary) / "previous"
        if output.exists():
            output.rename(backup)
        try:
            staging.rename(output)
        except BaseException:
            if backup.exists():
                backup.rename(output)
            raise

    print(f"{session.name}: {len(rows)} verified pairs, {dict(sizes)}, "
          f"{vanished} foreground masks became empty", flush=True)
    if overlaps:
        print(f"  Foreground mask round-trip IoU: min={min(overlaps):.4f}, "
              f"P5={np.percentile(overlaps, 5):.4f}, median={np.median(overlaps):.4f} "
              f"({len(overlaps)} masks)", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=CONFIG)
    parser.add_argument("--long-edge", type=int, default=640)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--session", action="append", help="Session directory name. Repeat to select more.")
    args = parser.parse_args()
    if args.long_edge < 1 or args.workers < 1:
        parser.error("Long edge and workers must be positive")
    config_path = args.config.expanduser().resolve()
    config = yaml.safe_load(config_path.read_text())
    dataset_dir = config.get("dataset_dir2") or config["dataset_dir"]
    dataset = (config_path.parent / Path(dataset_dir).expanduser()).resolve()
    sessions = {index.parents[1].name: index.parents[1]
                for index in dataset.glob(f"sessionID_*/{NEAR_REVIEW}/{COMBINED_NEAR}")}
    names = args.session or sorted(sessions)
    if not names or set(names) - sessions.keys():
        parser.error("No combined index found for one or more requested sessions")
    cv2.setNumThreads(1)
    for name in names:
        resize_session(sessions[name], args.long_edge, args.workers)


if __name__ == "__main__":
    main()
