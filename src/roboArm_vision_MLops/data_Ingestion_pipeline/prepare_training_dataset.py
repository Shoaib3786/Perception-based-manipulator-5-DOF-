"""Export consistent RoboArm splits and binary-foreground segmentation targets."""
import argparse
from collections import Counter, defaultdict
import hashlib
import json
from pathlib import Path
import shutil
import tempfile

import cv2
import numpy as np
from scipy.optimize import Bounds, LinearConstraint, milp
from scipy.sparse import lil_matrix
import yaml

from label_visualization import save_preview
from raw_data_analysis import COMBINED_NEAR, CONFIG, NEAR_REVIEW, write_jsonl

SPLITS = ("train", "val", "test")
TARGETS = (0.8, 0.1, 0.1)
VERSION = "roboarm_foreground_v1"


def load_frames(dataset, analysis):
    frames, groups = {}, {}
    for index in sorted(dataset.glob(f"sessionID_*/{NEAR_REVIEW}/{COMBINED_NEAR}")):
        session = index.parents[1]
        resized = session / "resized_dataset/640"
        image_dir, mask_dir = resized / "images", resized / "annotation_masks"
        with index.open(encoding="utf-8") as stream:
            rows = [json.loads(line) for line in stream]
        for field, folder in (("image", image_dir), ("mask", mask_dir)):
            expected = {Path(row[field]).name for row in rows}
            if len(expected) != len(rows) or expected != {path.name for path in folder.iterdir()}:
                raise ValueError(f"Index and resized inventory disagree: {folder}")

        for row in rows:
            image = image_dir / Path(row["image"]).name
            mask = mask_dir / Path(row["mask"]).name
            key = image.stem
            if key in frames or key != mask.stem:
                raise ValueError(f"Incorrect or duplicate pair: {image} / {mask}")
            decoded = cv2.imread(str(image), cv2.IMREAD_COLOR)
            binary = cv2.imread(str(mask), cv2.IMREAD_UNCHANGED)
            if (decoded is None or binary is None or binary.dtype != np.uint8
                    or binary.shape != decoded.shape[:2] or max(binary.shape) != 640
                    or np.any((binary != 0) & (binary != 255))):
                raise ValueError(f"Invalid resized binary pair: {image}")
            foreground = cv2.countNonZero(binary) > 0
            if foreground != bool(set(row["class_ids"]) - {0}):
                raise ValueError(f"Mask foreground and class metadata disagree: {image}")
            frames[key] = {
                **row, "session": session.name, "resized_image": image, "resized_mask": mask,
                "resized_width": binary.shape[1], "resized_height": binary.shape[0],
                "resized_rgb_pixels_sha256": hashlib.sha256(decoded).hexdigest(),
                "foreground": foreground,
            }

        report = analysis / session.name / "processed_nearduplicates_analysis/duplicate_processing.json"
        groups[session.name] = json.loads(report.read_text())["clusters"]
    if not frames:
        raise ValueError(f"No resized datasets found in {dataset}")
    return frames, groups


def connected_groups(frames, clusters):
    parents = {key: key for key in frames}

    def root(key):
        while parents[key] != key:
            parents[key] = parents[parents[key]]
            key = parents[key]
        return key

    def connect(first, second):
        left, right = root(first), root(second)
        if left != right:
            parents[max(left, right)] = min(left, right)

    anchors = {}
    for stem, row in frames.items():
        session, camera = row["session"], row["camera_id"]
        linked_by = [("resized_pixels", row["resized_rgb_pixels_sha256"])]
        if row.get("rgb_sha256"):
            linked_by.append(("source_bytes", row["rgb_sha256"]))
        if row.get("change_id") is not None:
            linked_by.append(("capture_change", session, row["change_id"]))
        if row.get("source"):
            linked_by.append(("legacy_recording", session, str(Path(row["source"]).parent), camera))
        for key in linked_by:
            connect(stem, anchors.setdefault(key, stem))

    frame_sessions = defaultdict(set)
    for stem, row in frames.items():
        frame_sessions[row["session"]].add(stem)
    for session, records in clusters.items():
        for record in records:
            stems = (set(record["candidates"]) | set(record["unflagged_references"]) | {record["reference"]})
            members = sorted(stems & frame_sessions[session])
            for other in members[1:]:
                connect(members[0], other)

    groups = defaultdict(list)
    for stem in frames:
        groups[root(stem)].append(stem)
    return dict(sorted(groups.items()))


def split_groups(frames, groups):
    """Balance intact groups against target counts and preserve positives in each split."""
    ids = list(groups)
    sessions = sorted({row["session"] for row in frames.values()})
    classes = sorted({class_id for row in frames.values() for class_id in row["class_ids"]})
    counters = []
    for stems in groups.values():
        counts = Counter()
        for stem in stems:
            row = frames[stem]
            counts["total", None] += 1
            counts["session", row["session"]] += 1
            counts["positive", row["session"]] += int(row["foreground"])
            counts["positive_global", None] += int(row["foreground"])
            counts["negative_global", None] += int(not row["foreground"])
            counts["negative", row["session"]] += int(not row["foreground"])
            counts["camera", row["camera_id"]] += 1
            for class_id in set(row["class_ids"]):
                counts["class", class_id] += 1
        counters.append(counts)

    features = [(("total", None), 10), (("positive_global", None), 2), (("negative_global", None), 2)]
    features += [(("session", session), 3) for session in sessions]
    features += [(("class", class_id), 1) for class_id in classes]
    features += [(("camera", camera), 1) for camera in sorted({row["camera_id"] for row in frames.values()})]
    required = [("positive", session) for session in sessions
                if sum(counts["positive", session] > 0 for counts in counters) >= 3]
    required.append(("negative_global", None))
    required += [("negative", session) for session in sessions
                 if sum(counts["negative", session] > 0 for counts in counters) >= 3]

    group_variables = len(ids) * len(SPLITS)
    variables = group_variables + len(features) * len(SPLITS)
    constraint_rows = len(ids) + len(SPLITS) * (len(required) + 2 * len(features))
    matrix = lil_matrix((constraint_rows, variables))
    low = np.full(constraint_rows, -np.inf)
    high = np.full(constraint_rows, np.inf)
    objective = np.zeros(variables)
    for index in range(len(ids)):
        matrix[index, index * 3:index * 3 + 3] = 1
        low[index] = high[index] = 1

    constraint = len(ids)
    for split, fraction in enumerate(TARGETS):
        columns = np.arange(split, group_variables, 3)
        for feature in required:
            values = [count[feature] for count in counters]
            matrix[constraint, columns] = values
            # Keep negatives in held-out splits when independent capture groups permit it.
            low[constraint] = max(1, int(sum(values) * fraction * .5)) if feature[0] == "negative" else 1
            constraint += 1
        for feature_index, (feature, weight) in enumerate(features):
            values = np.array([count[feature] for count in counters])
            total = int(values.sum())
            target = total * fraction
            slack = group_variables + split * len(features) + feature_index
            objective[slack] = weight / max(1, total)
            for sign in (1, -1):
                matrix[constraint, columns] = sign * values
                matrix[constraint, slack] = -1
                high[constraint] = sign * target
                constraint += 1

    solution = milp(
        objective, integrality=np.r_[np.ones(group_variables), np.zeros(variables - group_variables)],
        bounds=Bounds(np.zeros(variables), np.r_[np.ones(group_variables), np.full(variables-group_variables, np.inf)]),
        constraints=LinearConstraint(matrix.tocsr(), low, high),
        options={"time_limit": 35, "mip_rel_gap": 0.01},
    )
    if solution.x is None:
        raise RuntimeError(f"No grouped split found: {solution.message}")
    assignment = solution.x[:group_variables].reshape(-1, 3)
    if not np.allclose(assignment, np.round(assignment)) or not np.allclose(assignment.sum(axis=1), 1):
        raise RuntimeError("Split optimizer returned a nonintegral assignment")
    return {key: SPLITS[int(split)] for key, split in zip(ids, assignment.argmax(axis=1))}


def mask_rle(component, x, y, width, height):
    """Encode a component as uncompressed, column-major COCO RLE."""
    points = np.flatnonzero(component.T)
    positions = (points // component.shape[0] + x) * height + points % component.shape[0] + y
    breaks = np.flatnonzero(np.diff(positions) > 1)
    starts = positions[np.r_[0, breaks + 1]]
    stops = positions[np.r_[breaks, len(positions) - 1]] + 1
    counts = np.empty(2 * len(starts) + 1, dtype=np.int64)
    counts[0] = starts[0]
    counts[1::2] = stops - starts
    counts[2:-1:2] = starts[1:] - stops[:-1]
    counts[-1] = width * height - stops[-1]
    return {"size": [height, width], "counts": counts.tolist()}


def polygon(component, x, y, width, height):
    contours, _ = cv2.findContours(component, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    contour = max(contours, key=cv2.contourArea).reshape(-1, 2)
    if len(contour) < 3 or cv2.contourArea(contour) == 0:
        short, wide = component.shape
        points = np.array([[.25, .25], [wide - .25, .25],
                           [wide - .25, short - .25], [.25, short - .25]])
    else:
        points = contour.astype(np.float64) + .25
    return (points + [x, y]) / [width, height]


def label_map_targets(labels):
    """Yield each native class/instance region, including disconnected visible pieces."""
    values = labels.astype(np.uint32)
    packed = (values[:, :, 0] << 16) | (values[:, :, 1] << 8) | values[:, :, 2]
    packed[values[:, :, 0] == 0] = 0
    for code in np.unique(packed):
        if not code:
            continue
        component = (packed == code).astype(np.uint8)
        x, y, w, h = cv2.boundingRect(component)
        cropped = component[y:y+h, x:x+w]
        yield int(code) >> 16, int(code) & 65535, x, y, w, h, int(cropped.sum()), cropped


def instance_polygon(component, x, y, width, height):
    contours, _ = cv2.findContours(component, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if len(contours) <= 1:
        return polygon(component, x, y, width, height)
    # YOLO accepts one polygon per object. Join disconnected visible regions with
    # a retraced bridge and measure the resulting approximation against the RLE.
    pieces = sorted(contours, key=cv2.contourArea, reverse=True)
    outline = pieces[0].reshape(-1, 2).astype(float) + .25
    for contour in pieces[1:]:
        ring = contour.reshape(-1, 2).astype(float) + .25
        distances = ((outline[:, None, :] - ring[None, :, :]) ** 2).sum(axis=2)
        left, right = np.unravel_index(distances.argmin(), distances.shape)
        ring = np.roll(ring, -right, axis=0)
        outline = np.concatenate((outline[:left+1], ring, ring[:1], outline[left:]))
    if len(outline) < 3 or np.ptp(outline[:, 0]) == 0 or np.ptp(outline[:, 1]) == 0:
        return polygon(component, x, y, width, height)
    return (outline + [x, y]) / [width, height]


def binary_targets(binary):
    count, labels, boxes, _ = cv2.connectedComponentsWithStats(binary, connectivity=8)
    for label in range(1, count):
        x, y, w, h, area = map(int, boxes[label])
        yield 1, label, x, y, w, h, area, (labels[y:y+h, x:x+w] == label).astype(np.uint8)


def prepare_instance_inputs(frames, dataset, classes):
    excluded = []
    accepted = {}
    for stem, row in frames.items():
        path = dataset / row["session"] / "resized_dataset/640/instance_labels" / (stem + ".png")
        labels = cv2.imread(str(path), cv2.IMREAD_UNCHANGED) if path.is_file() else None
        binary = cv2.imread(str(row["resized_mask"]), cv2.IMREAD_GRAYSCALE)
        source = row.get("instance_label_source")
        if (labels is None or labels.dtype != np.uint8 or labels.shape != (*binary.shape, 3)
                or source not in ("gazebo_instance_segmentation", "hsv_estimated_instances")):
            raise ValueError(f"Missing or invalid resized label map or provenance: {path}")
        target = labels[:, :, 0] != 0
        if np.any(target & (binary == 0)):
            raise ValueError(f"Label map exceeds the binary foreground mask: {path}")
        found = set(map(int, np.unique(labels[:, :, 0]))) - {0}
        expected = set(row["class_ids"]) - {0}
        if not found <= (classes.keys() & expected):
            raise ValueError(f"Unexpected label classes in {path}")
        foreground = cv2.countNonZero(binary)
        coverage = int(np.count_nonzero(target)) / foreground if foreground else 1.0
        known_counts = Counter(entry["class_id"] for entry in row.get("instances") or [])
        planes = labels[target].astype(np.uint32)
        keys = np.unique((planes[:, 0] << 16) | (planes[:, 1] << 8) | planes[:, 2])
        found_counts = Counter(int(key) >> 16 for key in keys)
        count_disagreement = bool(known_counts and found_counts != known_counts)
        # Partial pseudo-masks would teach the model that missed objects are background.
        if (found != expected or coverage < .90 or count_disagreement
                or (source == "gazebo_instance_segmentation" and coverage != 1)):
            excluded.append({"image": str(row["resized_image"]), "map": str(path),
                             "source": source, "foreground_coverage": coverage,
                             "missing_classes": sorted(expected - found),
                             "known_instance_counts": dict(known_counts),
                             "estimated_instance_counts": dict(found_counts)})
            continue
        accepted[stem] = {**row, "resized_instance_map": path}
    return accepted, excluded


def coco_document(names):
    return {"info": {"description": "RoboArm segmentation with per-image label provenance"},
            "licenses": [], "images": [], "annotations": [],
            "categories": [{"id": i + 1, "name": name} for i, name in names.items()]}


def yolo_config(destination, sources, names):
    return {"path": str(destination), **sources, "names": names}


def export_frames(staging, destination, frames, groups, group_splits, *, names=None):
    instance = names is not None
    names = names or {0: "foreground"}
    sessions = sorted({row["session"] for row in frames.values()})
    data = {(session, split): coco_document(names) for session in sessions for split in SPLITS}
    combined = {split: coco_document(names) for split in SPLITS}
    index = []
    stats = defaultdict(Counter)
    annotation_id = 0
    split_for = {stem: (group, group_splits[group]) for group, members in groups.items() for stem in members}
    folders = ["images", "annotation_masks", "labels"]
    if instance:
        folders.extend(("semantic_masks", "label_previews"))
    for session in sessions:
        for split in SPLITS:
            for folder in folders:
                (staging / session / folder / split).mkdir(parents=True)
        config = yolo_config(destination / session, {split: f"images/{split}" for split in SPLITS}, names)
        (staging / session / "data.yaml").write_text(yaml.safe_dump(config, sort_keys=False))

    for image_id, (stem, row) in enumerate(sorted(frames.items()), 1):
        session = row["session"]
        group, split = split_for[stem]
        output = staging / session
        image, mask = row["resized_image"], row["resized_mask"]
        width, height = row["resized_width"], row["resized_height"]
        image_rel = Path("images") / split / image.name
        mask_rel = Path("annotation_masks") / split / mask.name
        shutil.copy2(image, output / image_rel)
        shutil.copy2(mask, output / mask_rel)
        binary = cv2.imread(str(mask), cv2.IMREAD_GRAYSCALE)
        semantic_rel = None
        source = row.get("instance_label_source", "binary_component_proxy")
        if instance:
            instance_rel = Path("instance_labels") / split / mask.name
            (output / instance_rel).parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(row["resized_instance_map"], output / instance_rel)
            labels = cv2.imread(str(output / instance_rel), cv2.IMREAD_UNCHANGED)
            targets = list(label_map_targets(labels))
            semantic = labels[:, :, 0].copy()
            semantic[(semantic == 0) & (binary != 0)] = 255
            semantic_rel = Path("semantic_masks") / split / mask.name
            save_preview(labels[:, :, 0], output / "label_previews" / split / mask.name, labels)
            if not cv2.imwrite(str(output / semantic_rel), semantic):
                raise OSError(f"Cannot save semantic labels: {output / semantic_rel}")
        else:
            targets = list(binary_targets(binary))
        target = {"id": image_id, "file_name": image_rel.as_posix(), "width": width, "height": height,
                  "annotation_source": source}
        coco = data[session, split]
        coco["images"].append(target)
        combined[split]["images"].append({**target, "file_name": (Path(session) / image_rel).as_posix()})
        yolo = []
        rendered = np.zeros_like(binary)
        for class_id, instance_id, x, y, w, h, area, component in targets:
            outline = (instance_polygon if instance else polygon)(component, x, y, width, height)
            coordinates = [f"{value:.9f}" for value in outline.ravel()]
            yolo.append(f"{class_id - 1} " + " ".join(coordinates) + "\n")
            serialized = np.array(coordinates, dtype=np.float64).reshape(-1, 2)
            cv2.fillPoly(rendered, [(serialized * [width, height]).astype(np.int32)], 255)
            annotation_id += 1
            item = {"id": annotation_id, "image_id": image_id, "category_id": class_id,
                    "bbox": [x, y, w, h], "area": area, "iscrowd": 0,
                    "instance_id": instance_id, "annotation_source": source,
                    "segmentation": mask_rle(component, x, y, width, height)}
            coco["annotations"].append(item)
            combined[split]["annotations"].append(item)
        if row["foreground"] != bool(yolo):
            raise ValueError(f"Object/frame mismatch while exporting YOLO labels: {image}")
        if yolo:
            (output / "labels" / split / f"{stem}.txt").write_text("".join(yolo))
        counts = stats[session, split]
        counts["images"] += 1
        counts["foreground_images"] += row["foreground"]
        counts["instances"] += len(targets)
        counts[source] += 1
        if instance:
            binary = (labels[:, :, 0] != 0).astype(np.uint8) * 255
        if targets:
            intersection = cv2.countNonZero(cv2.bitwise_and(binary, rendered))
            union = cv2.countNonZero(cv2.bitwise_or(binary, rendered))
            counts["polygon_masks_below_0.95_iou"] += intersection / union < .95
            counts["minimum_polygon_iou"] = min(counts.get("minimum_polygon_iou", 1), intersection / union)

        index.append({"session_id": session, "split": split, "group": group, "camera_id": row["camera_id"],
                      "original_class_ids": row["class_ids"], "resized_rgb_pixels_sha256": row["resized_rgb_pixels_sha256"],
                      "image": (Path(session) / image_rel).as_posix(), "mask": (Path(session) / mask_rel).as_posix(),
                      "annotation_source": source})
        if semantic_rel is not None:
            index[-1]["semantic_mask"] = (Path(session) / semantic_rel).as_posix()
            index[-1]["instance_label_map"] = str(row["resized_instance_map"])
            index[-1]["exported_instance_label_map"] = (Path(session) / instance_rel).as_posix()

    for (session, split), document in data.items():
        folder = staging / session / "coco"
        folder.mkdir(exist_ok=True)
        (folder / f"instances_{split}.json").write_text(json.dumps(document, separators=(",", ":")))
    folder = staging / "coco"
    folder.mkdir()
    for split, document in combined.items():
        (folder / f"instances_{split}.json").write_text(json.dumps(document, separators=(",", ":")))
    sources = {split: [f"{session}/images/{split}" for session in sessions] for split in SPLITS}
    (staging / "data.yaml").write_text(yaml.safe_dump(yolo_config(destination, sources, names), sort_keys=False))
    write_jsonl(staging / "split_manifest.jsonl", index)
    summary = {session: {split: dict(stats[session, split]) for split in SPLITS} for session in sessions}
    (staging / "split_summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=CONFIG)
    parser.add_argument("--instance", action="store_true", help="Export six-class instance maps alongside the binary baseline")
    args = parser.parse_args()
    path = args.config.expanduser().resolve()
    config = yaml.safe_load(path.read_text())
    dataset = (path.parent / Path(config.get("dataset_dir2") or config["dataset_dir"])).resolve()
    analysis = (path.parent / config["analysis_dir"]).resolve()
    destination = dataset.parent / "model_Fit_dataset"
    export_root = destination
    baseline = export_root / "binary_foreground" / "split_manifest.jsonl"
    if not baseline.is_file():
        baseline = export_root / "split_manifest.jsonl"
    destination = export_root / ("instance_segmentation" if args.instance else "binary_foreground")
    if destination.exists() and any(destination.iterdir()):
        raise FileExistsError(f"Existing files in {destination}; refusing to overwrite the training dataset")
    cv2.setNumThreads(1)
    frames, clusters = load_frames(dataset, analysis)
    groups = connected_groups(frames, clusters)
    names = None
    excluded = []
    if args.instance:
        if baseline.is_file():
            with baseline.open(encoding="utf-8") as file:
                previous = {Path(row["image"]).stem: row["split"] for row in map(json.loads, file)}
        else:
            previous = {}
        if previous.keys() == frames.keys() and all(len({previous[key] for key in group}) == 1
                                                    for group in groups.values()):
            assignments = {group: previous[stems[0]] for group, stems in groups.items()}
        else:
            assignments = split_groups(frames, groups)
        frames, excluded = prepare_instance_inputs(frames, dataset, config["classes"])
        groups = {key: [stem for stem in group if stem in frames] for key, group in groups.items()}
        groups = {key: group for key, group in groups.items() if group}
        if {assignments[key] for key in groups} != set(SPLITS):
            raise ValueError("Quality filtering left an empty training, validation or test split")
        names = {key - 1: config["classes"][key]["name"] for key in sorted(config["classes"]) if key != 0}
    else:
        assignments = split_groups(frames, groups)
    destination.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".training-export-", dir=destination.parent) as work:
        staging = Path(work) / destination.name
        staging.mkdir()
        summary = export_frames(staging, destination, frames, groups, assignments, names=names)
        if args.instance:
            write_jsonl(staging / "excluded_for_label_review.jsonl", excluded)
            print(f"{len(excluded)} resized pairs excluded for incomplete label maps", flush=True)
        (staging / ".training_export").write_text(VERSION + "\n")
        backup = Path(work) / "previous"
        if destination.exists():
            destination.rename(backup)
        try:
            staging.rename(destination)
        except BaseException:
            if backup.exists():
                backup.rename(destination)
            raise
    if args.instance:
        shutil.copyfile(destination / "data.yaml", export_root / "data.yaml")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
