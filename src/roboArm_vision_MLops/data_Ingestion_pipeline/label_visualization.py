"""Render readable class colors from numeric RoboArm label maps."""
import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path

import cv2
import numpy as np
import yaml

from raw_data_analysis import COMBINED_NEAR, CONFIG, NEAR_REVIEW

# OpenCV BGR colors for background, pink box, yellow apple, red apple,
# green box, purple box, green apple. Magenta identifies ignored pixels.
PALETTE = np.zeros((256, 3), dtype=np.uint8)
collection_config = Path(__file__).parents[1] / "data_collection_pipeline/collection.yaml"
colors = yaml.safe_load(collection_config.read_text())["preview_colors_bgr"]
PALETTE[:7] = [colors[i] for i in range(7)]
PALETTE[255] = (230, 75, 230)


def save_preview(classes, path, packed=None):
    if classes.dtype != np.uint8 or classes.ndim != 2 or not set(np.flatnonzero(np.bincount(classes.ravel()))) <= (set(range(7)) | {255}):
        raise ValueError(f"Unknown class indices for {path}")
    preview = PALETTE[classes]
    if packed is not None:
        # Draw a separator at boundaries between adjacent instances of the same class.
        for axis in (0, 1):
            first = (slice(None, -1), slice(None)) if axis == 0 else (slice(None), slice(None, -1))
            second = (slice(1, None), slice(None)) if axis == 0 else (slice(None), slice(1, None))
            edge = ((classes[first] == classes[second]) & (classes[first] != 0)
                    & ((packed[first][..., 1] != packed[second][..., 1])
                       | (packed[first][..., 2] != packed[second][..., 2])))
            preview[first][edge] = (250, 250, 250)
    path.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(path), preview, [cv2.IMWRITE_PNG_COMPRESSION, 1]):
        raise OSError(f"Cannot save preview: {path}")


def render_map(label_path, mask_path, preview_path, expected, resume=False):
    label = cv2.imread(str(label_path), cv2.IMREAD_UNCHANGED)
    mask = cv2.imread(str(mask_path), cv2.IMREAD_UNCHANGED)
    if (label is None or label.dtype != np.uint8 or label.ndim != 3 or label.shape[2] != 3
            or mask is None or label.shape[:2] != mask.shape):
        raise ValueError(f"Invalid label-map pair: {label_path}")
    classes = label[:, :, 0]
    found = set(np.flatnonzero(np.bincount(classes.ravel()))) - {0}
    foreground = mask != 0
    if not found <= expected or np.any((classes != 0) & ~foreground):
        raise ValueError(f"Label class or foreground mismatch: {label_path}")
    cached = cv2.imread(str(preview_path)) if resume and preview_path.is_file() else None
    if cached is None or cached.shape != label.shape:
        save_preview(classes, preview_path, label)
    return bool(found), bool(foreground.any()), bool(expected)


def records(path):
    with path.open(encoding="utf-8") as file:
        return [json.loads(line) for line in file if line.strip()]


def audit_and_render(root, jobs, pool, resume):
    counts = Counter()
    unexpected = []
    for job, (has_labels, has_mask, expected) in zip(jobs, pool.map(lambda job: render_map(*job, resume=resume), jobs)):
        counts["maps"] += 1
        counts["foreground_maps"] += has_labels
        counts["background_maps"] += not has_labels and not has_mask and not expected
        if not has_labels and (has_mask or expected):
            unexpected.append(str(job[0]))
    print(root, dict(counts), "unexpected_black", len(unexpected), flush=True)
    return unexpected


def export_previews(export, pool, resume):
    rows = records(export / "split_manifest.jsonl")

    def render(row):
        local = row.get("exported_instance_label_map")
        source = export / local if local else Path(row["instance_label_map"])
        target = export / row["session_id"] / "label_previews" / row["split"] / source.name
        return render_map(source, export / row["mask"], target, set(row["original_class_ids"]) - {0}, resume)

    counts = Counter()
    for row, (positive, binary_positive, expected) in zip(rows, pool.map(render, rows)):
        image = Path(row["image"])
        path = export / row["session_id"] / "labels" / row["split"] / image.with_suffix(".txt").name
        content = path.read_text().strip() if path.is_file() else ""
        if positive != bool(content) or positive != binary_positive or positive != expected:
            raise ValueError(f"Training image has inconsistent foreground annotations: {image}")
        counts["foreground"] += positive
        counts["background"] += not positive
        if not positive:
            path.unlink(missing_ok=True)
    print("Training", dict(counts), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=CONFIG)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--resume", action="store_true", help="Reuse readable previews with matching dimensions")
    args = parser.parse_args()
    path = args.config.resolve()
    config = yaml.safe_load(path.read_text())
    dataset = (path.parent / (config.get("dataset_dir2") or config["dataset_dir"])).resolve()
    analysis = (path.parent / config["analysis_dir"]).resolve()
    cv2.setNumThreads(1)
    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        for index in sorted(dataset.glob("sessionID_*/raw_dataset/manifest.jsonl")):
            raw = index.parent
            rows = records(index)
            jobs = [(raw / "instance_labels" / row["instance_label_map"],
                     raw / "annotation_masks" / row["mask"],
                     raw / "label_previews" / row["instance_label_map"], set(row["class_ids"]) - {0})
                    for row in rows] if rows and all(row.get("instance_label_map") for row in rows) else []
            issues = audit_and_render(raw, jobs, pool, args.resume)
            combined = raw.parent / NEAR_REVIEW / COMBINED_NEAR
            resized = raw.parent / "resized_dataset/640"
            if combined.is_file() and (resized / "instance_labels").is_dir():
                jobs = []
                for row in records(combined):
                    name = Path(row["mask"]).name
                    jobs.append((resized / "instance_labels" / name, resized / "annotation_masks" / name,
                                 resized / "label_previews" / name, set(row["class_ids"]) - {0}))
                issues.extend(audit_and_render(resized, jobs, pool, args.resume))
            report = analysis / raw.parent.name / "instance_label_backfill"
            report.mkdir(parents=True, exist_ok=True)
            (report / "black_map_audit.json").write_text(json.dumps({"unexpected_black_maps": issues}, indent=2) + "\n")
        export = dataset.parent / "model_Fit_dataset/instance_segmentation"
        if export.is_dir():
            export_previews(export, pool, args.resume)


if __name__ == "__main__":
    main()
