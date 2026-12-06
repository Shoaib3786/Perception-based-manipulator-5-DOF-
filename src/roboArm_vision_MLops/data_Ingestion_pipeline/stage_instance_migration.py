"""Stage historical sessions as color instance PNGs without editing the originals."""
import argparse
import hashlib
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import shutil
import tempfile

import cv2
import numpy as np
import yaml

from raw_dataAnalysis import (
    CONFIG, ENCODING, UNKNOWN, annotation_foreground, colorize, instance_map_path,
    load_all_manifest, raw_annotation_path, read_manifest, unpack, write_jsonl,
)


def migrate_map(label_path, mask_path, row, output):
    annotation = cv2.imread(str(mask_path), cv2.IMREAD_UNCHANGED)
    silhouette = annotation_foreground(annotation, row)
    labels = unpack(annotation if label_path == mask_path
                    else cv2.imread(str(label_path), cv2.IMREAD_UNCHANGED))
    if (silhouette is None or labels is None or labels.shape[:2] != silhouette.shape
            or np.any((silhouette != 0) & (silhouette != 255))):
        raise ValueError(f"Invalid annotation pair: {mask_path} / {label_path}")
    classified = labels[:, :, 0] != 0
    if np.any(classified & (silhouette == 0)):
        raise ValueError(f"Instance pixels fall outside the foreground mask: {label_path}")
    unknown = ~classified & (silhouette != 0)
    if row.get("instance_label_source") == "gazebo_instance_segmentation" and np.any(unknown):
        raise ValueError(f"Native Gazebo annotation has unclassified foreground: {label_path}")
    converted = labels.copy()
    converted[unknown, 0] = UNKNOWN
    if not cv2.imwrite(str(output), colorize(converted), [cv2.IMWRITE_PNG_COMPRESSION, 3]):
        raise OSError(f"Could not write {output}")
    saved = unpack(cv2.imread(str(output), cv2.IMREAD_UNCHANGED))
    if (saved is None or not np.array_equal(saved, converted)
            or not np.array_equal(saved[:, :, 0] != 0, silhouette != 0)):
        raise ValueError(f"Round-trip verification failed: {output}")
    return int(np.count_nonzero(unknown))


def stage_session(manifest, destination, pool):
    raw = manifest.parent
    rows = read_manifest(manifest)
    if not rows or len({row["image"] for row in rows}) != len(rows):
        raise ValueError(f"Empty manifest or duplicate RGB filenames: {manifest}")
    output = destination / raw.parent.name / "raw_dataset"
    (output / "images").mkdir(parents=True)
    (output / "instance_labels").mkdir()
    for row in rows:
        names = [row["image"], row["mask"], row.get("instance_label_map")]
        if (any(not name or Path(name).name != name for name in names)
                or len({Path(name).stem for name in names}) != 1):
            raise ValueError(f"Invalid filenames in {manifest}: {names}")
    if {p.name for p in (raw / "images").glob("*.jpg")} != {row["image"] for row in rows}:
        raise ValueError(f"RGB inventory disagrees with {manifest}")

    def convert(row):
        image = row["image"]
        source_image = raw / "images" / image
        target_image = output / "images" / image
        shutil.copy2(source_image, target_image)
        image_bytes = source_image.read_bytes()
        if target_image.read_bytes() != image_bytes:
            raise ValueError(f"RGB copy differs from source: {image}")
        if row.get("rgb_sha256") and hashlib.sha256(image_bytes).hexdigest() != row["rgb_sha256"]:
            raise ValueError(f"RGB checksum differs from manifest: {image}")
        name = row["mask"]
        unknown = migrate_map(instance_map_path(raw, row), raw_annotation_path(raw, row), row,
                              output / "instance_labels" / name)
        return {**row, "instance_label_map": name, "mask_encoding": ENCODING}, unknown

    converted = list(pool.map(convert, rows))
    write_jsonl(output / "manifest.jsonl", (row for row, _ in converted))
    print(f"{raw.parent.name}: {len(rows)} RGB/instance pairs verified, "
          f"{sum(count for _, count in converted):,} unclassified foreground pixels preserved", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=CONFIG)
    parser.add_argument("--output", type=Path, required=True, help="New independent dataset directory")
    parser.add_argument("--session", action="append", help="Session name. Default: all sessions.")
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    path = args.config.expanduser().resolve()
    config = yaml.safe_load(path.read_text())
    dataset = (path.parent / Path(config.get("dataset_dir2") or config["dataset_dir"]).expanduser()).resolve()
    output = args.output.expanduser().resolve()
    if args.workers < 1:
        parser.error("--workers must be positive")
    if output.exists() or output == dataset or dataset in output.parents:
        parser.error("Choose an unused output path outside the source dataset")
    manifests = {p.parent.parent.name: p for p in load_all_manifest(dataset)}
    names = sorted(set(args.session or manifests))
    if not names or set(names) - manifests.keys():
        parser.error("No raw manifest found for one or more requested sessions")
    output.parent.mkdir(parents=True, exist_ok=True)
    cv2.setNumThreads(1)
    with tempfile.TemporaryDirectory(prefix=".instance-migration-", dir=output.parent) as temp:
        staging = Path(temp) / "dataset"
        with ThreadPoolExecutor(max_workers=args.workers) as pool:
            for name in names:
                stage_session(manifests[name], staging, pool)
        staging.rename(output)
    print(f"Verified copies staged at {output}", flush=True)


if __name__ == "__main__":
    main()
