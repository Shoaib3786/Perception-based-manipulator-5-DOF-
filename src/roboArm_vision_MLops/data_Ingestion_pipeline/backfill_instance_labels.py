"""Generate class-aware instance estimates from existing RGB and binary masks."""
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
from raw_data_analysis import COMBINED_NEAR, CONFIG, NEAR_REVIEW, write_jsonl

# The legacy HSV tracker used these ranges with native Gazebo class IDs.
HSV_RANGES = {
    1: [((148, 95, 35), (169, 255, 255))],
    2: [((24, 65, 40), (37, 189, 255))],
    3: [((0, 130, 40), (12, 255, 255)), ((170, 130, 40), (179, 255, 255))],
    4: [((54, 90, 35), (86, 255, 255))],
    5: [((120, 95, 30), (147, 255, 255))],
    6: [((28, 190, 40), (40, 255, 255))],
}


def estimate_labels(image, foreground, expected, known_counts):
    planes = np.zeros((*foreground.shape, 3), np.uint8)
    if not expected or not foreground.any():
        return planes
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    class_map = np.zeros(foreground.shape, np.uint8)
    if len(expected) == 1:
        # The manifest supplies the single class; the saved mask supplies its silhouette.
        class_map[foreground] = next(iter(expected))
    else:
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        overlap = np.zeros(foreground.shape, np.uint8)
        for class_id in sorted(expected):
            selected = np.zeros(foreground.shape, np.uint8)
            for lower, upper in HSV_RANGES[class_id]:
                selected |= cv2.inRange(hsv, lower, upper)
            selected = cv2.morphologyEx(selected, cv2.MORPH_CLOSE, kernel).astype(bool) & foreground
            overlap[selected] += 1
            class_map[selected] = class_id
        class_map[overlap != 1] = 0

    # OpenCV writes BGR. The PNG's RGB bytes are [instance low, instance high, class].
    instance_id = 0
    minimum = max(8, int(foreground.size * 0.000015))
    for class_id in sorted(expected):
        count, components, stats, _ = cv2.connectedComponentsWithStats(
            cv2.compare(class_map, class_id, cv2.CMP_EQ), connectivity=8)
        keep = [i for i in range(1, count) if stats[i, cv2.CC_STAT_AREA] >= minimum]
        keep.sort(key=lambda i: (-stats[i, cv2.CC_STAT_AREA], i))
        known = known_counts.get(class_id)
        if known == 1 and keep:
            # One visible instance can have several disconnected regions.
            groups = [keep]
        else:
            chosen = keep if known is None else keep[:known]
            groups = [[i] for i in chosen]
        mapping = np.zeros(count, dtype=np.uint16)
        for group in groups:
            instance_id += 1
            if instance_id > 65535:
                raise ValueError("Too many visible components for a 16-bit instance ID")
            mapping[group] = instance_id
        pixels = mapping[components]
        selected = pixels != 0
        ids = pixels[selected]
        planes[selected] = np.column_stack((np.full(ids.shape, class_id), ids >> 8, ids & 255))
    return planes


def load_rows(path):
    with path.open(encoding="utf-8") as file:
        return [json.loads(line) for line in file if line.strip()]


def generate_one(row, raw, target):
    image_path = raw / "images" / row["image"]
    mask_path = raw / "annotation_masks" / row["mask"]
    if image_path.stem != mask_path.stem:
        raise ValueError(f"Mismatched raw pair: {image_path}")
    rgb = image_path.read_bytes()
    if row.get("rgb_sha256") and hashlib.sha256(rgb).hexdigest() != row["rgb_sha256"]:
        raise ValueError(f"Raw checksum mismatch: {image_path}")
    image = cv2.imdecode(np.frombuffer(rgb, np.uint8), cv2.IMREAD_COLOR)
    binary = cv2.imread(str(mask_path), cv2.IMREAD_UNCHANGED)
    if (image is None or binary is None or binary.dtype != np.uint8 or binary.shape != image.shape[:2]
            or np.any((binary != 0) & (binary != 255))):
        raise ValueError(f"Invalid source RGB and mask: {image_path}")
    foreground = binary == 255
    expected = set(row["class_ids"]) - {0}
    known_counts = Counter(instance["class_id"] for instance in row.get("instances") or [])
    name = image_path.stem + ".png"
    source = row.get("instance_label_source")
    existing = raw / "instance_labels" / name
    if existing.is_file() and source == "gazebo_instance_segmentation":
        labels = cv2.imread(str(existing), cv2.IMREAD_UNCHANGED)
        if (labels is None or labels.dtype != np.uint8 or labels.shape != image.shape
                or not np.array_equal(labels[:, :, 0] != 0, foreground)):
            raise ValueError(f"Gazebo label map does not match the binary mask: {existing}")
    else:
        labels = estimate_labels(image, foreground, expected, known_counts)
        source = "hsv_estimated_instances"
        saved = target / name
        if not cv2.imwrite(str(saved), labels, [cv2.IMWRITE_PNG_COMPRESSION, 3]):
            raise OSError(f"Cannot write {saved}")
        if not np.array_equal(cv2.imread(str(saved), cv2.IMREAD_UNCHANGED), labels):
            raise ValueError(f"Lossless label verification failed: {saved}")

    found = {int(value) for value in np.unique(labels[:, :, 0])} - {0}
    if not found <= expected:
        raise ValueError(f"Label map disagrees with manifest classes: {image_path}")
    save_preview(labels[:, :, 0], target.parent / "label_previews" / name, labels)
    missing = int(np.count_nonzero(foreground & (labels[:, :, 0] == 0)))
    total = int(np.count_nonzero(foreground))
    counts = Counter()
    for class_id in found:
        instances = labels[labels[:, :, 0] == class_id, 1:]
        counts[class_id] = len(np.unique(instances[:, 0].astype(np.uint16)*256 + instances[:, 1]))
    count_disagreement = counts != known_counts if known_counts else False
    details = {"instance_label_map": name, "instance_label_source": source}
    review = {"image": row["image"], "missing_classes": sorted(expected - found),
              "unassigned_foreground_pixels": missing, "foreground_pixels": total,
              "known_instance_count_disagreement": count_disagreement}
    return details, review


def backfill(session, analysis, workers):
    raw = session / "raw_dataset"
    manifest = raw / "manifest.jsonl"
    rows = load_rows(manifest)
    if len(rows) != len({row["image"] for row in rows}):
        raise ValueError(f"Duplicate raw manifest rows: {manifest}")
    output = raw / "instance_labels"
    previews = raw / "label_previews"
    known = {Path(row["image"]).stem + ".png" for row in rows}
    for folder in (output, previews):
        if folder.is_symlink() or (folder.exists() and any(
                p.is_symlink() or not p.is_file() or p.name not in known for p in folder.iterdir())):
            raise ValueError(f"Unexpected files in {folder}")
    updates, review = {}, []
    counts = Counter()
    with tempfile.TemporaryDirectory(prefix=".label-backfill-", dir=raw) as tmp:
        staged = Path(tmp) / "labels"
        staged.mkdir()
        (Path(tmp) / previews.name).mkdir()
        with ThreadPoolExecutor(max_workers=workers) as pool:
            outcomes = pool.map(lambda row: generate_one(row, raw, staged), rows)
            for i, (row, (fields, issues)) in enumerate(zip(rows, outcomes), 1):
                updates[row["image"]] = fields
                counts[fields["instance_label_source"]] += 1
                if any(issues[k] for k in ("missing_classes", "unassigned_foreground_pixels",
                                              "known_instance_count_disagreement")):
                    review.append(issues)
                if i % 4000 == 0:
                    print(f"{session.name}: {i}/{len(rows)} maps verified", flush=True)
        for fields in updates.values():
            label = fields["instance_label_map"]
            if fields["instance_label_source"] == "gazebo_instance_segmentation":
                # Preserve native maps without rewriting any compressed bytes.
                (staged / label).hardlink_to(output / label)
        combined = session / NEAR_REVIEW / COMBINED_NEAR
        combined_rows = load_rows(combined) if combined.is_file() else []
        replacements = [{**row, **updates[Path(row["image"]).name],
                         "instance_label_map": str(output / updates[Path(row["image"]).name]["instance_label_map"])}
                        for row in combined_rows]
        moved = []
        try:
            for source, folder in ((staged, output), (Path(tmp) / previews.name, previews)):
                backup = Path(tmp) / (folder.name + ".previous")
                if folder.exists():
                    folder.rename(backup)
                moved.append((source, folder, backup))
                source.rename(folder)
            write_jsonl(manifest, ({**row, **updates[row["image"]]} for row in rows))
            if combined_rows:
                write_jsonl(combined, replacements)
        except BaseException:
            for source, folder, backup in reversed(moved):
                if folder.exists():
                    folder.rename(source)
                if backup.exists():
                    backup.rename(folder)
            write_jsonl(manifest, rows)
            raise
    report = analysis / session.name / "instance_label_backfill"
    report.mkdir(parents=True, exist_ok=True)
    write_jsonl(report / "review.jsonl", review)
    (report / "summary.json").write_text(json.dumps({"maps_by_source": dict(counts),
        "frames_with_unassigned_pixels_or_missing_classes": len(review)}, indent=2) + "\n")
    print(f"{session.name}: {dict(counts)}, {len(review)} flagged for review", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=CONFIG)
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    if args.workers < 1:
        parser.error("--workers must be positive")
    path = args.config.resolve()
    config = yaml.safe_load(path.read_text())
    dataset = (path.parent / (config.get("dataset_dir2") or config["dataset_dir"])).resolve()
    analysis = (path.parent / config["analysis_dir"]).resolve()
    manifests = sorted(dataset.glob("sessionID_*/raw_dataset/manifest.jsonl"))
    if not manifests:
        parser.error(f"No raw manifests found under {dataset}")
    cv2.setNumThreads(1)
    for manifest in manifests:
        backfill(manifest.parents[1], analysis, args.workers)


if __name__ == "__main__":
    main()
