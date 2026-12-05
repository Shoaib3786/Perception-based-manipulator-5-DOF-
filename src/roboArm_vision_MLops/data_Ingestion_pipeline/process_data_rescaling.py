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

from label_visualization import save_preview
from raw_data_analysis import COMBINED_NEAR, CONFIG, NEAR_REVIEW


def dimensions(width, height, long_edge):
    scale = long_edge / max(width, height)
    return max(1, round(width * scale)), max(1, round(height * scale))


def valid_binary(mask):
    return (mask is not None and mask.ndim == 2 and mask.dtype == np.uint8
            and cv2.countNonZero(mask) == cv2.countNonZero(cv2.compare(mask, 255, cv2.CMP_EQ)))


def resize_label_map(row, destination, target, original_shape):
    path = Path(row["instance_label_map"])
    labels = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
    if labels is None or labels.dtype != np.uint8 or labels.shape != (*original_shape, 3):
        raise ValueError(f"Invalid source label map: {path}")
    resized = cv2.resize(labels, target, interpolation=cv2.INTER_NEAREST_EXACT)
    output = destination / (Path(row["image"]).stem + ".png")
    if not cv2.imwrite(str(output), resized, [cv2.IMWRITE_PNG_COMPRESSION, 3]):
        raise OSError(f"Cannot save {output}")
    if not np.array_equal(cv2.imread(str(output), cv2.IMREAD_UNCHANGED), resized):
        raise ValueError(f"Lossless label-map verification failed: {output}")
    save_preview(resized[:, :, 0], destination.parent / "label_previews" / output.name, resized)


def resize_labels_only(output, rows, long_edge, workers):
    if not all(row.get("instance_label_map") for row in rows):
        raise ValueError("Every indexed pair needs an instance label map")
    for folder, field in (("images", "image"), ("annotation_masks", "mask")):
        if {path.name for path in (output / folder).iterdir()} != {Path(row[field]).name for row in rows}:
            raise ValueError(f"Resized pair inventory disagrees with combined index: {output / folder}")
    destination = output / "instance_labels"
    names = {Path(row["image"]).stem + ".png" for row in rows}
    if destination.exists() and (destination.is_symlink() or
            any(not p.is_file() or p.is_symlink() or p.name not in names for p in destination.iterdir())):
        raise ValueError(f"Unexpected files in {destination}")

    def convert(row):
        width, height = row["width"], row["height"]
        target = dimensions(width, height, long_edge)
        mask = cv2.imread(str(output / "annotation_masks" / Path(row["mask"]).name), cv2.IMREAD_UNCHANGED)
        if mask is None or mask.shape != target[::-1]:
            raise ValueError(f"Resized mask geometry disagrees with label map target: {row['mask']}")
        resize_label_map(row, staging, target, (height, width))

    with tempfile.TemporaryDirectory(prefix=".label-resize-", dir=output) as temp:
        staging = Path(temp) / "instance_labels"
        staging.mkdir()
        with ThreadPoolExecutor(max_workers=workers) as pool:
            for _ in pool.map(convert, rows):
                pass
        moved = []
        try:
            for folder in ("instance_labels", "label_previews"):
                target = output / folder
                backup = Path(temp) / (folder + ".previous")
                if target.exists():
                    if target.is_symlink() or any(not item.is_file() or item.is_symlink() or item.name not in names
                                                   for item in target.iterdir()):
                        raise ValueError(f"Unexpected files in {target}")
                    target.rename(backup)
                moved.append((target, backup))
                (Path(temp) / folder).rename(target)
        except BaseException:
            for target, backup in reversed(moved):
                if target.exists():
                    target.rename(Path(temp) / target.name)
                if backup.exists():
                    backup.rename(target)
            raise
    print(f"{output.parents[1].name}: {len(rows)} resized label maps verified", flush=True)


def resize_pair(row, output, long_edge):
    image_path, mask_path = Path(row["image"]), Path(row["mask"])
    image_bytes = image_path.read_bytes()
    if row.get("rgb_sha256") and hashlib.sha256(image_bytes).hexdigest() != row["rgb_sha256"]:
        raise ValueError(f"Source RGB checksum differs from manifest: {image_path}")
    image = cv2.imdecode(np.frombuffer(image_bytes, np.uint8), cv2.IMREAD_COLOR)
    mask = cv2.imread(str(mask_path), cv2.IMREAD_UNCHANGED)
    if image is None or not valid_binary(mask) or mask.shape != image.shape[:2]:
        raise ValueError(f"Invalid source image–mask pair: {image_path}")
    height, width = mask.shape
    if "width" in row and "height" in row and (width, height) != (row["width"], row["height"]):
        raise ValueError(f"Source dimensions differ from manifest: {image_path}")

    target = dimensions(width, height, long_edge)
    interpolation = cv2.INTER_AREA if max(width, height) >= long_edge else cv2.INTER_LINEAR
    rgb = cv2.resize(image, target, interpolation=interpolation)
    binary = cv2.resize(mask, target, interpolation=cv2.INTER_NEAREST_EXACT)
    image_out = output / "images" / image_path.name
    mask_out = output / "annotation_masks" / mask_path.name
    if not cv2.imwrite(str(image_out), rgb, [cv2.IMWRITE_JPEG_QUALITY, 95]):
        raise OSError(f"Cannot save {image_out}")
    if not cv2.imwrite(str(mask_out), binary, [cv2.IMWRITE_PNG_COMPRESSION, 3]):
        raise OSError(f"Cannot save {mask_out}")

    saved_rgb = cv2.imread(str(image_out), cv2.IMREAD_COLOR)
    saved_mask = cv2.imread(str(mask_out), cv2.IMREAD_UNCHANGED)
    if saved_rgb is None or saved_rgb.shape[:2] != target[::-1] or not np.array_equal(saved_mask, binary):
        raise ValueError(f"Saved pair failed size or mask verification: {image_out}")
    if row.get("instance_label_map"):
        resize_label_map(row, output / "instance_labels", target, mask.shape)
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


def resize_session(session, long_edge, workers, *, labels_only=False):
    index = session / NEAR_REVIEW / COMBINED_NEAR
    rows = load_index(index)
    if not rows:
        print(f"{session.name}: empty combined index, skipped", flush=True)
        return
    parent = session / "resized_dataset"
    output = parent / str(long_edge)
    if labels_only:
        resize_labels_only(output, rows, long_edge, workers)
        return
    parent.mkdir(exist_ok=True)
    label_count = sum(bool(row.get("instance_label_map")) for row in rows)
    if label_count not in (0, len(rows)):
        raise ValueError("Instance labels must be available for every indexed pair or none")
    folders = {"images", "annotation_masks"}
    if label_count:
        folders.update(("instance_labels", "label_previews"))
    for folder, key in (("images", "image"), ("annotation_masks", "mask")):
        if output.exists() and (output / folder).is_dir():
            expected = {Path(row[key]).name for row in rows}
            if any(item.name not in expected or item.is_symlink() or not item.is_file()
                   for item in (output / folder).iterdir()):
                raise ValueError(f"Unexpected files in existing output: {output / folder}")
    if output.exists() and (output.is_symlink()
            or not {"images", "annotation_masks"} <= {item.name for item in output.iterdir()} <= folders
            or any(not item.is_dir() or item.is_symlink() for item in output.iterdir())):
        raise ValueError(f"Unexpected existing output at {output}")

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
    parser.add_argument("--labels-only", action="store_true", help="Add resized label maps to existing RGB and mask folders")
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
        resize_session(sessions[name], args.long_edge, args.workers, labels_only=args.labels_only)


if __name__ == "__main__":
    main()
