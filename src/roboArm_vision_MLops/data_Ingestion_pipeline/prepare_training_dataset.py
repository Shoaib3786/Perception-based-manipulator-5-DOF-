"""Export leakage-aware six-class YOLO segmentation splits."""
import argparse
from collections import Counter, defaultdict
import hashlib
import json
from pathlib import Path
import shutil
import tempfile
from fcntl import flock, LOCK_EX

import cv2
import numpy as np
from scipy.optimize import Bounds, LinearConstraint, milp
from scipy.sparse import lil_matrix
import yaml

from raw_dataAnalysis import COMBINED_NEAR, CONFIG, NEAR_REVIEW, UNKNOWN, unpack

SPLITS = ("train", "val", "test")
TARGETS = (0.8, 0.1, 0.1)


def load_frames(dataset, analysis, sessions=None):
    frames, groups = {}, {}
    for index in sorted(dataset.glob(f"sessionID_*/{NEAR_REVIEW}/{COMBINED_NEAR}")):
        session = index.parents[1]
        if sessions is not None and session.name not in sessions:
            continue
        resized = session / "resized_dataset/640"
        image_dir, label_dir = resized / "images", resized / "instance_labels"
        historical_masks = resized / "annotation_masks"
        with index.open(encoding="utf-8") as stream:
            rows = [json.loads(line) for line in stream]
        for field, folder in (("image", image_dir), ("mask", label_dir)):
            expected = {Path(row[field]).name for row in rows}
            if len(expected) != len(rows) or expected != {path.name for path in folder.iterdir()}:
                raise ValueError(f"Index and resized inventory disagree: {folder}")

        for row in rows:
            image = image_dir / Path(row["image"]).name
            label_path = label_dir / Path(row["mask"]).name
            key = image.stem
            if key in frames or key != label_path.stem:
                raise ValueError(f"Incorrect or duplicate pair: {image} / {label_path}")
            decoded = cv2.imread(str(image), cv2.IMREAD_COLOR)
            labels = unpack(cv2.imread(str(label_path), cv2.IMREAD_UNCHANGED))
            historical_mask = historical_masks / label_path.name
            binary = (cv2.imread(str(historical_mask), cv2.IMREAD_UNCHANGED) if historical_mask.is_file()
                      else cv2.compare(labels[:, :, 0], 0, cv2.CMP_NE) if labels is not None else None)
            if (decoded is None or labels is None or binary is None or binary.dtype != np.uint8
                    or binary.shape != decoded.shape[:2] or max(binary.shape) != 640
                    or np.any((binary != 0) & (binary != 255))):
                raise ValueError(f"Invalid resized binary pair: {image}")
            foreground = cv2.countNonZero(binary) > 0
            if foreground != bool(set(row["class_ids"]) - {0}):
                raise ValueError(f"Mask foreground and class metadata disagree: {image}")
            frames[key] = {
                **row, "session": session.name, "resized_image": image, "resized_mask": historical_mask if historical_mask.is_file() else None,
                "resized_instance_map": label_path,
                "resized_width": binary.shape[1], "resized_height": binary.shape[0],
                "resized_rgb_pixels_sha256": hashlib.sha256(decoded).hexdigest(),
                "foreground": foreground,
            }

        report = analysis / session.name / "processed_nearduplicates_analysis/duplicate_processing.json"
        groups[session.name] = json.loads(report.read_text())["clusters"]
    if sessions is not None and set(sessions) - groups.keys():
        raise ValueError("Missing retained index for one or more requested sessions")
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
    if len(ids) < len(SPLITS):
        raise ValueError("Three nonempty splits require at least three independent frame groups")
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
    required.append(("total", None))
    for role in ("positive_global", "negative_global"):
        feature = (role, None)
        if sum(counts[feature] > 0 for counts in counters) >= len(SPLITS):
            required.append(feature)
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
    packed[(values[:, :, 0] == 0) | (values[:, :, 0] == UNKNOWN)] = 0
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


def prepare_instance_inputs(frames, classes):
    excluded = []
    accepted = {}
    for stem, row in frames.items():
        path = row["resized_instance_map"]
        labels = unpack(cv2.imread(str(path), cv2.IMREAD_UNCHANGED))
        binary = (cv2.imread(str(row["resized_mask"]), cv2.IMREAD_GRAYSCALE) if row["resized_mask"]
                  else cv2.compare(labels[:, :, 0], 0, cv2.CMP_NE) if labels is not None else None)
        source = row.get("instance_label_source")
        if (labels is None or labels.dtype != np.uint8 or binary is None or labels.shape != (*binary.shape, 3)
                or source not in ("gazebo_instance_segmentation", "hsv_estimated_instances")):
            raise ValueError(f"Missing or invalid resized label map or provenance: {path}")
        target = (labels[:, :, 0] != 0) & (labels[:, :, 0] != UNKNOWN)
        if np.any(target & (binary == 0)):
            raise ValueError(f"Label map exceeds the binary foreground mask: {path}")
        found = set(map(int, np.unique(labels[:, :, 0]))) - {0, UNKNOWN}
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


def yolo_config(destination, sources, names):
    return {"path": str(destination), **sources, "names": names}


def export_frames(staging, destination, frames, groups, assignments, names):
    sessions = sorted({row["session"] for row in frames.values()})
    stats = defaultdict(Counter)
    split_for = {stem: (group, assignments[group]) for group, members in groups.items() for stem in members}
    for session in sessions:
        for split in SPLITS:
            for folder in ("images", "labels"):
                (staging / session / folder / split).mkdir(parents=True)

    for stem, row in sorted(frames.items()):
        session = row["session"]
        group, split = split_for[stem]
        image = row["resized_image"]
        width, height = row["resized_width"], row["resized_height"]
        image_rel = Path(session) / "images" / split / image.name
        shutil.copy2(image, staging / image_rel)
        labels = unpack(cv2.imread(str(row["resized_instance_map"]), cv2.IMREAD_UNCHANGED))
        yolo = []
        rendered = np.zeros((height, width), dtype=np.uint8)
        for class_id, _, x, y, _, _, _, component in label_map_targets(labels):
            outline = instance_polygon(component, x, y, width, height)
            coordinates = [f"{value:.9f}" for value in outline.ravel()]
            yolo.append(f"{class_id - 1} " + " ".join(coordinates) + "\n")
            serialized = np.array(coordinates, dtype=np.float64).reshape(-1, 2)
            cv2.fillPoly(rendered, [(serialized * [width, height]).astype(np.int32)], 255)
        if row["foreground"] != bool(yolo):
            raise ValueError(f"Object/frame mismatch while exporting YOLO labels: {image}")
        if yolo:
            (staging / session / "labels" / split / f"{stem}.txt").write_text("".join(yolo))
        source = row["instance_label_source"]
        counts = stats[session, split]
        counts["images"] += 1
        counts["foreground_images"] += row["foreground"]
        counts["instances"] += len(yolo)
        counts[source] += 1
        if yolo:
            binary = ((labels[:, :, 0] != 0) & (labels[:, :, 0] != UNKNOWN)).astype(np.uint8) * 255
            intersection = cv2.countNonZero(cv2.bitwise_and(binary, rendered))
            union = cv2.countNonZero(cv2.bitwise_or(binary, rendered))
            iou = intersection / union
            counts["polygon_masks_below_0.95_iou"] += iou < .95
            counts["minimum_polygon_iou"] = min(counts.get("minimum_polygon_iou", 1), iou)

    sources = {split: [f"{session}/images/{split}" for session in sessions] for split in SPLITS}
    (staging / "data.yaml").write_text(yaml.safe_dump(yolo_config(destination, sources, names), sort_keys=False))
    return {session: {split: dict(stats[session, split]) for split in SPLITS} for session in sessions}


def published_sessions(destination):
    if destination.is_symlink() or (destination.exists() and not destination.is_dir()):
        raise ValueError(f"Invalid YOLO output directory: {destination}")
    if not destination.exists():
        return set()
    sessions = set()
    for entry in destination.iterdir():
        if entry.name == "data.yaml" and entry.is_file() and not entry.is_symlink():
            continue
        if (entry.is_symlink() or not entry.is_dir() or not entry.name.startswith("sessionID_")
                or {item.name for item in entry.iterdir()} != {"images", "labels"}
                or any(item.is_symlink() or not item.is_dir() for item in entry.iterdir())):
            raise ValueError(f"Unexpected entry in YOLO export: {entry}")
        sessions.add(entry.name)
    return sessions


def export_dataset(dataset, analysis, config, destination, sessions=None):
    destination.parent.mkdir(parents=True, exist_ok=True)
    with (destination.parent / f".{destination.name}.lock").open("a") as lock:
        flock(lock, LOCK_EX)
        existing = published_sessions(destination)
        selected = set(sessions) | existing if sessions is not None else None
        publish_dataset(dataset, analysis, config, destination, selected)


def publish_dataset(dataset, analysis, config, destination, sessions):
    frames, clusters = load_frames(dataset, analysis, sessions)
    groups = connected_groups(frames, clusters)
    frames, excluded = prepare_instance_inputs(frames, config["classes"])
    groups = {key: [stem for stem in group if stem in frames] for key, group in groups.items()}
    groups = {key: members for key, members in groups.items() if members}
    assignments = split_groups(frames, groups)
    ids = sorted(set(config["classes"]) - {0})
    if ids != list(range(1, len(ids) + 1)):
        raise ValueError("Foreground class IDs must be contiguous starting at one")
    names = {key - 1: config["classes"][key]["name"] for key in ids}
    with tempfile.TemporaryDirectory(prefix=".training-export-", dir=destination.parent) as work:
        staging = Path(work) / destination.name
        staging.mkdir()
        summary = export_frames(staging, destination, frames, groups, assignments, names)
        previous = Path(work) / "previous"
        if destination.exists():
            destination.rename(previous)
        try:
            staging.rename(destination)
        except BaseException:
            if previous.exists():
                previous.rename(destination)
            raise
    print(f"{len(excluded)} resized pairs excluded for incomplete label maps", flush=True)
    print(json.dumps(summary, indent=2))
    print(f"YOLO dataset: {destination / 'data.yaml'}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=CONFIG)
    parser.add_argument("--output", type=Path, help="Override the model_dataset output directory")
    parser.add_argument("--session", action="append", help="Session directory name. Repeat to select more than one.")
    args = parser.parse_args()
    path = args.config.expanduser().resolve()
    config = yaml.safe_load(path.read_text())
    dataset = (path.parent / Path(config.get("dataset_dir2") or config["dataset_dir"]).expanduser()).resolve()
    analysis = (path.parent / config["analysis_dir"]).resolve()
    cv2.setNumThreads(1)
    export_dataset(dataset, analysis, config, (args.output or dataset.parent / "model_dataset").expanduser().absolute(), args.session)


if __name__ == "__main__":
    main()
