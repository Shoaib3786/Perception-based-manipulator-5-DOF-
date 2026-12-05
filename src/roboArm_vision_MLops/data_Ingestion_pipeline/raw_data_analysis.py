"""Audit captured RGB frames and their binary foreground annotations."""
import argparse
from collections import Counter, defaultdict, deque
import hashlib
import json
from pathlib import Path
import shutil
import tempfile
import cv2
import numpy as np
import yaml

CONFIG = Path(__file__).with_name("analysis_variable.yaml")
NEAR_REVIEW = "nearduplicates_data"
FLAGGED_NEAR = "flagged_nearduplicates_data.jsonl"
COMBINED_NEAR = "after_nearduplicatesProcess_combined_dataset.jsonl"


def write_jsonl(path, rows):
    """Publish a complete index without exposing a partly written file."""
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent,
                                         prefix=".index-", delete=False) as stream:
            temporary = Path(stream.name)
            for row in rows:
                stream.write(json.dumps(row) + "\n")
        temporary.replace(path)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


CATEGORIES = (
    "nearduplicates_data", 
    "blur_data", 
    "wrong_annotation",
    "resolution_error_annotation", 
    "aspect_ratio_error_annotation", 
    "pairing_errors",
)

def size(pixels):
    return None if pixels is None else (pixels.shape[1], pixels.shape[0])

def reduced(pixels, long_edge, interpolation):
    width, height = size(pixels)
    scale = min(1, long_edge / max(width, height))
    return cv2.resize(pixels, (max(1, round(width * scale)), max(1, round(height * scale))),
                      interpolation=interpolation)

class RawImageDataAnalysis:
    def __init__(self, config, flags):
        self.config = config
        self.flags = flags
        self.class_counts = Counter()
        self.resolutions = Counter()
        self.aspects = Counter()
        self.blur_scores = []
        self.near_duplicates = {}
        self.exact_pixels = {}
        self.recent = defaultdict(lambda: deque(maxlen=config["near_duplicates"]["window"]))
        self.comparable = 0

    def objectClasswise_image_distribution(self, class_ids):
        self.class_counts.update(class_ids)

    def image_resolution(self, dimensions):
        self.resolutions[f"{dimensions[0]}×{dimensions[1]}"] += 1

    def image_aspect_ratio(self, dimensions):
        width, height = dimensions
        divisor = int(np.gcd(width, height))
        self.aspects[f"{width // divisor}:{height // divisor}"] += 1

    def image_blur(self, stem, image):
        settings = self.config["blur"]
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        gray = reduced(gray, settings["long_edge"], cv2.INTER_AREA)
        score = float(cv2.Laplacian(gray, cv2.CV_64F).var())
        self.blur_scores.append(score)
        if score < settings["laplacian_variance_below"]:
            self.flags["blur_data"][stem] = {"laplacian_variance": round(score, 4)}

    """
    Levels of finding duplicates:
    1. file Hash --> use SHA256 for finding exact byte-by-byte duplicates
    2. Perceptual Hashing --> use pHash,dHash,aHash for finding near dup;icates but mostly works well for exact duplicates
    3. Embedded Similarity(similarity Duplicates) --> use CLIP or SigLIP
    """
    def image_nearduplicates(self, stem, row, image, mask):
        settings = self.config["near_duplicates"]
        edge = settings["thumbnail_long_edge"]
        key = (row["camera_id"], tuple(sorted(row["class_ids"])), size(image))
        self.comparable += 1
        exact_key = (key[1:], hashlib.sha256(image).digest(), hashlib.sha256(mask).digest())
        previous = self.exact_pixels.setdefault(exact_key, stem)
        rgb = reduced(image, edge, cv2.INTER_AREA)
        binary_mask = cv2.compare(reduced(mask, edge, cv2.INTER_AREA), 0, cv2.CMP_GT)
        if previous != stem:
            self.near_duplicates[stem] = {"reference": previous, "match": "exact_decoded_pair"}
        else:
            best = None
            for reference, old_rgb, old_mask in self.recent[key]:
                mae = cv2.norm(rgb, old_rgb, cv2.NORM_L1) / rgb.size
                if mae > settings["max_rgb_mae"]:
                    continue
                union = cv2.bitwise_or(binary_mask, old_mask)
                union_size = cv2.countNonZero(union)
                iou = cv2.countNonZero(cv2.bitwise_and(binary_mask, old_mask)) / union_size if union_size else 1.0
                foreground_mae = (cv2.norm(rgb, old_rgb, cv2.NORM_L1, mask=union) / (3 * union_size)
                                  if union_size else 0.0)
                if iou < settings["min_mask_iou"] or foreground_mae > settings["max_foreground_rgb_mae"]:
                    continue
                if best is None or mae < best["rgb_mae"]:
                    best = {"reference": reference, "match": "near", "rgb_mae": mae,
                            "foreground_rgb_mae": foreground_mae, "mask_iou": iou}
            if best is not None:
                self.near_duplicates[stem] = best
        self.recent[key].append((stem, rgb, binary_mask))

class RawMaskAnnotationDataAnalysis:
    def __init__(self, class_ids, flags):
        self.class_ids = set(class_ids)
        self.flags = flags
        self.class_counts = Counter()

    def objectClasswise_mask_distribution(self, stem, row, mask):
        errors = []
        if mask.ndim != 2 or mask.dtype != np.uint8 or np.any((mask != 0) & (mask != 255)):
            errors.append("mask_must_be_single_channel_uint8_with_values_0_and_255")
        white = int(np.count_nonzero(mask == 255))
        if row is None:
            errors.append("missing_manifest_row")
        else:
            ids = row["class_ids"]
            if not isinstance(ids, list) or not ids or any(
                type(class_id) is not int or class_id not in self.class_ids for class_id in ids
            ) or len(set(ids)) != len(ids) or (0 in ids and ids != [0]):
                errors.append("invalid_class_ids")
            else:
                counts = row.get("class_pixels", {})
                valid_counts = isinstance(counts, dict) and set(counts) == {
                    str(class_id) for class_id in ids if class_id != 0
                } and all(type(value) is int and value > 0 for value in counts.values())
                if (ids == [0]) != (white == 0):
                    errors.append("background_or_foreground_disagrees_with_manifest")
                if not valid_counts:
                    errors.append("class_pixel_keys_or_counts_disagree_with_class_ids")
                elif counts:
                    total = sum(counts.values())
                    # Legacy HSV class masks may overlap. Gazebo assigns one label per pixel.
                    if row.get("annotation_source") == "gazebo_instance_segmentation":
                        instances = Counter()
                        instance_rows = row.get("instances")
                        if isinstance(instance_rows, list) and all(
                            isinstance(instance, dict)
                            and type(instance.get("class_id")) is int
                            and type(instance.get("instance_id")) is int
                            and type(instance.get("pixels")) is int and instance["pixels"] > 0
                            for instance in instance_rows
                        ):
                            for instance in instance_rows:
                                instances[str(instance["class_id"])] += instance["pixels"]
                        else:
                            errors.append("invalid_gazebo_instance_rows")
                        if total != white or dict(instances) != counts:
                            errors.append("gazebo_class_or_instance_counts_disagree_with_mask")
                    elif not max(counts.values()) <= white <= total:
                        errors.append("legacy_foreground_count_inconsistent_with_manifest")
            if not errors:
                self.class_counts.update(ids)
        if errors:
            self.flags["wrong_annotation"][stem] = {"errors": errors, "white_pixels": white}
        return not errors

    def mask_resolution(self, stem, image_size, mask_size):
        if image_size != mask_size:
            self.flags["resolution_error_annotation"][stem] = {"image": image_size, "mask": mask_size}

    def mask_aspect_ratio(self, stem, image_size, mask_size):
        if image_size[0] * mask_size[1] != image_size[1] * mask_size[0]:
            self.flags["aspect_ratio_error_annotation"][stem] = {"image": image_size, "mask": mask_size}

def inventory(raw, folder, extension):
    return {path.stem: path for path in (raw / folder).glob(f"*{extension}") if path.is_file()}

def load_manifest(manifest, flags, *, absolute=False):
    rows = {}
    if not manifest.is_file():
        return rows
    with manifest.open(encoding="utf-8") as stream:
        for line_number, line in enumerate(stream, 1):
            try:
                row = json.loads(line)
                name = row["image"]
                stem = Path(name).stem
                mask = row["mask"]
                valid_paths = (Path(name).is_absolute() and Path(mask).is_absolute()
                               if absolute else name == Path(name).name and mask == Path(mask).name)
                if (not valid_paths or Path(name).name != stem + ".jpg" or Path(mask).name != stem + ".png"
                        or type(row["camera_id"]) is not str
                        or not isinstance(row["class_ids"], list)):
                    raise ValueError("Invalid pair names, camera or class list")
            except (ValueError, KeyError, TypeError) as error:
                flags["pairing_errors"][f"manifest_line_{line_number}"] = {"error": str(error)}
                continue
            if stem in rows:
                flags["pairing_errors"][stem] = {"error": "duplicate_manifest_row"}
            else:
                rows[stem] = row
    return rows

def plots(output, rgb, masks, classes, threshold):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 2, figsize=(13, 8), layout="constrained")
    labels = [entry["name"] for entry in classes.values()]
    positions = np.arange(len(classes))
    axes[0, 0].bar(positions - 0.18, [rgb.class_counts[i] for i in classes], 0.36, label="RGB manifest")
    axes[0, 0].bar(positions + 0.18, [masks.class_counts[i] for i in classes], 0.36, label="Consistent mask")
    axes[0, 0].set_xticks(positions, labels, rotation=30, ha="right")
    axes[0, 0].set_title("Images per class")
    axes[0, 0].legend()
    for ax, values, title in ((axes[0, 1], rgb.resolutions, "RGB resolution"),
                              (axes[1, 0], rgb.aspects, "RGB aspect ratio")):
        ax.bar(list(values), list(values.values()))
        ax.set_title(title)
    axes[1, 1].hist(np.log1p(rgb.blur_scores), bins=30)
    axes[1, 1].axvline(np.log1p(threshold), color="red", linestyle="--", label="Review threshold")
    axes[1, 1].set_xlabel("log(1 + Laplacian variance)")
    axes[1, 1].set_title("RGB sharpness scores")
    axes[1, 1].legend()
    fig.savefig(output / "distribution.png", dpi=150)
    plt.close(fig)

    count = len(rgb.near_duplicates)
    eligible = rgb.comparable
    fig, ax = plt.subplots(figsize=(6, 3.3), layout="constrained")
    ax.bar(["Repeat candidates", "Other compared frames"], [count, eligible - count])
    rate = 100 * count / eligible if eligible else 0
    ax.set_title(f"Repeat candidates: {count}/{eligible} ({rate:.1f}%)")
    ax.set_ylabel("Image–mask pairs")
    fig.savefig(output / "near_duplicates.png", dpi=150)
    plt.close(fig)

def write_review(session, output, report, rgb, masks, config, flags, images, annotations):
    previous = output / "summary.json"
    old_flags = {}
    if previous.is_file():
        old_flags = json.loads(previous.read_text())["flags"]
    for category in CATEGORIES:
        destination = session / category
        if destination.exists() and category not in old_flags and any(destination.iterdir()):
            raise FileExistsError(f"Existing review folder without this audit's report: {destination}")

    exact = {stem for stem, match in flags["nearduplicates_data"].items()
             if match["match"] == "exact_decoded_pair"}
    output.parent.mkdir(parents=True, exist_ok=True)
    with (tempfile.TemporaryDirectory(prefix=".audit-", dir=session) as staging,
          tempfile.TemporaryDirectory(prefix=".report-", dir=output.parent) as staged_report):
        staged_report = Path(staged_report)
        staging = Path(staging)
        for category, entries in flags.items():
            dest = staging / category
            for folder, sources in (("images", images), ("annotation_masks", annotations)):
                (dest / folder).mkdir(parents=True)
                for stem in (entries.keys() & sources.keys()) - exact:
                    shutil.copy2(sources[stem], dest / folder / sources[stem].name)

        plots(staged_report, rgb, masks, config["classes"], config["blur"]["laplacian_variance_below"])
        (staged_report / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
        for category in CATEGORIES:
            dest = session / category
            for folder, extension in (("images", ".jpg"), ("annotation_masks", ".png")):
                review = dest / folder
                review.mkdir(parents=True, exist_ok=True)
                for stem in (set(old_flags.get(category, {})) - flags[category].keys()) | exact:
                    if Path(stem).name == stem:
                        (review / (stem + extension)).unlink(missing_ok=True)
                for path in (staging / category / folder).iterdir():
                    path.replace(review / path.name)
        output.mkdir(exist_ok=True)
        for path in staged_report.iterdir():
            path.replace(output / path.name)

def audit(session, config, analysis_dir, *, processed=False):
    raw = session / "raw_dataset"
    flags = {category: {} for category in CATEGORIES}
    if processed:
        manifest = session / NEAR_REVIEW / COMBINED_NEAR
        if not manifest.is_file():
            print(f"{session.name}: no combined index, skipped", flush=True)
            return
        rows = load_manifest(manifest, flags, absolute=True)
        images = {stem: Path(row["image"]) for stem, row in rows.items()}
        annotations = {stem: Path(row["mask"]) for stem, row in rows.items()}
    else:
        manifest = raw / "manifest.jsonl"
        images = inventory(raw, "images", ".jpg")
        annotations = inventory(raw, "annotation_masks", ".png")
        if not images and not annotations and not manifest.is_file():
            print(f"{session.name}: empty, skipped", flush=True)
            return
        rows = load_manifest(manifest, flags)
    rgb = RawImageDataAnalysis(config, flags)
    masks = RawMaskAnnotationDataAnalysis(config["classes"], flags)
    stems = sorted(images.keys() | annotations.keys() | rows.keys())
    for stem in stems:
        row = rows.get(stem)
        ids = row["class_ids"] if row is not None else []
        image_bytes = images[stem].read_bytes() if stem in images and images[stem].is_file() else None
        image = cv2.imdecode(np.frombuffer(image_bytes, np.uint8), cv2.IMREAD_COLOR) if image_bytes else None
        mask = cv2.imread(str(annotations[stem]), cv2.IMREAD_UNCHANGED) if stem in annotations and annotations[stem].is_file() else None
        issues = []
        if image is None:
            issues.append("missing_or_unreadable_image")
        if mask is None:
            issues.append("missing_or_unreadable_mask")
        if row is None:
            issues.append("missing_manifest_row")
        elif image is not None:
            if size(image) != (row.get("width"), row.get("height")):
                issues.append("rgb_dimensions_disagree_with_manifest")
            if row.get("rgb_sha256") and hashlib.sha256(image_bytes).hexdigest() != row["rgb_sha256"]:
                issues.append("rgb_checksum_disagrees_with_manifest")
        if issues:
            flags["pairing_errors"].setdefault(stem, {})["issues"] = issues
        if image is not None:
            rgb.objectClasswise_image_distribution({
                i for i in ids if type(i) is int and i in config["classes"]
            })
            rgb.image_resolution(size(image))
            rgb.image_aspect_ratio(size(image))
            rgb.image_blur(stem, image)
        if mask is not None:
            consistent = masks.objectClasswise_mask_distribution(stem, row, mask)
            if image is not None:
                masks.mask_resolution(stem, size(image), size(mask))
                masks.mask_aspect_ratio(stem, size(image), size(mask))
                if consistent and not issues and size(image) == size(mask):
                    rgb.image_nearduplicates(stem, row, image, mask)
    flags["nearduplicates_data"] = rgb.near_duplicates
    report = {
        "session": session.name, "counts": {"images": len(images), "masks": len(annotations),
                                             "manifest_rows": len(rows)},
        "class_names": {key: entry["name"] for key, entry in config["classes"].items()},
        "classwise_images": dict(rgb.class_counts), "classwise_consistent_masks": dict(masks.class_counts),
        "image_resolution": dict(rgb.resolutions), "image_aspect_ratio": dict(rgb.aspects),
        "blur_laplacian_variance": {
            name: round(float(np.percentile(rgb.blur_scores, percentile)), 4) if rgb.blur_scores else None
            for name, percentile in (("min", 0), ("p10", 10), ("median", 50), ("max", 100))
        },
        "near_duplicate_geometry": "preserve_aspect_ratio",
        "near_duplicate_comparable_pairs": rgb.comparable,
        "near_duplicate_match_types": dict(Counter(item["match"] for item in rgb.near_duplicates.values())),
        "thresholds": {name: config[name] for name in ("blur", "near_duplicates")},
        "flag_counts": {category: len(entries) for category, entries in flags.items()},
        "flags": flags,
    }
    output = analysis_dir / session.name / ("processed_nearduplicates_analysis" if processed
                                            else "raw_dataset_analysis")
    if processed:
        output.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(prefix=".report-", dir=output) as staged:
            staged = Path(staged)
            plots(staged, rgb, masks, config["classes"], config["blur"]["laplacian_variance_below"])
            (staged / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
            for path in staged.iterdir():
                path.replace(output / path.name)
    else:
        write_review(session, output, report, rgb, masks, config, flags, images, annotations)
    print(f"{session.name}: {len(images)} images, {len(annotations)} masks | {report['flag_counts']}", flush=True)

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=CONFIG)
    parser.add_argument("--session", action="append", help="Session directory name. Repeat to select more than one.")
    parser.add_argument("--processed", action="store_true", help="Audit processed pairs without exporting review copies")
    args = parser.parse_args()
    config_file = args.config.expanduser().resolve()
    config = yaml.safe_load(config_file.read_text())
    dataset = config_file.parent / Path(config["dataset_dir"]).expanduser()
    analysis_dir = config_file.parent / Path(config.get("analysis_dir", "../dataset_analysis")).expanduser()
    if args.session:
        if any(Path(name).name != name or name in (".", "..") for name in args.session):
            parser.error("--session must be a session directory name")
        sessions = [dataset / name for name in args.session]
        for session in sessions:
            if not (session / "raw_dataset").is_dir():
                parser.error(f"Missing raw dataset for {session.name}")
    else:
        sessions = sorted(path for path in dataset.iterdir()
        if path.name.startswith("sessionID_") and (path / "raw_dataset").is_dir())
    cv2.setNumThreads(1)
    for session in sessions:
        audit(session, config, analysis_dir, processed=args.processed)

if __name__ == "__main__":
    main()
