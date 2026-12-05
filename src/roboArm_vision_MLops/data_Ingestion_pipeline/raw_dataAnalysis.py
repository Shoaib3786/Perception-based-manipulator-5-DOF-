"""Explore each RoboArm capture's images, quality, and masked objects."""
# Perform EDA over for:
# 1. Image characteristics -->
# classID (wise duplicates , resolution, class) distribution
# camera (wise duplicates ,resolution, aspect ratio) distribution
# need to keep camera
# 2. Image Quality --> Blur distribution, brightness distribtuition, noise distribution...etc
# 3. Background/scene characteristics -->  edges, texture, ..etc
# 4. Foreground/object characteristics --> shape, size, texture, ..etc
import argparse
from collections import Counter, defaultdict, deque
import hashlib
import json
import math
from pathlib import Path

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml

from raw_data_analysis import FLAGGED_NEAR, NEAR_REVIEW, write_jsonl


CONFIG = Path(__file__).with_name("analysis_variable.yaml")

def size(pixels):
    return None if pixels is None else (pixels.shape[1], pixels.shape[0])

def reduced(pixels, long_edge, interpolation):
    width, height = size(pixels)
    scale = min(1, long_edge / max(width, height))
    return cv2.resize(pixels, (max(1, round(width * scale)), max(1, round(height * scale))),
                      interpolation=interpolation)

def save_yaml(folder, filename, report):
    folder.mkdir(parents=True, exist_ok=True)
    (folder / filename).write_text(yaml.safe_dump(report, sort_keys=False), encoding="utf-8")


def distributions(groups):
    return {
        key: {
            "samples": len(values),
            **{name: round(float(np.percentile(values, q)), 6)
               for name, q in (("min", 0), ("p10", 10), ("median", 50), ("p90", 90), ("max", 100))}
        }
        for key, values in sorted(groups.items()) if len(values)
    }


def bars(ax, counts, title):
    ax.bar(list(counts), list(counts.values()))
    ax.set_title(title)
    ax.tick_params(axis="x", labelrotation=30)
    ax.set_ylabel("Frames")


def boxplot(ax, groups, title):
    groups = {name: values for name, values in sorted(groups.items()) if len(values)}
    if groups:
        ax.boxplot(list(groups.values()), showfliers=False)
        ax.set_xticks(range(1, len(groups) + 1), list(groups), rotation=30, ha="right")
    else:
        ax.text(.5, .5, "No attributable samples", transform=ax.transAxes, ha="center")
    ax.set_title(title)


def membership_counts(rows):
    return dict(Counter(str(class_id) for row in rows for class_id in set(row["class_ids"])))


# Store All the methods output of the class ImageCharacteristics_analysis() within
# yaml file called Image_characteristics.yaml and also use the results to plot graphs
# for each of them, and then stores the .yaml file and graphical plots with in the
# directory: /home/shoaib-ubuntu/ros2_projects/roboArm_rosws/src/roboArm_vision_MLops/dataset_analysis/{sessionID}/raw_dataset_analysis/imageCharacteristics_analysis
class ImageCharacteristics_analysis:
    """Measure resolutions and class/camera balance and find repeat candidates."""

    def __init__(self, config, raw, focus):
        # self.images_path_list=manifest_record["image"]
        # self.masks_path_list=manifest_record["mask"]
        self.config = config
        self.raw = raw
        self.focus = focus
        self.focus_class_resolutions = defaultdict(Counter)
        self.by_class = Counter()
        self.by_camera = Counter()
        self.resolutions = Counter()
        self.aspects = Counter()
        self.class_resolutions = defaultdict(Counter)
        self.camera_resolutions = defaultdict(Counter)
        self.camera_aspects = defaultdict(Counter)
        self.class_by_camera = defaultdict(Counter)
        self.exact = []
        self.exact_reference = {}
        self.rgb_reference = {}
        self.rgb_mask_conflicts = []
        self.class_matches = []
        self.camera_matches = []
        window = config["near_duplicates"]["window"]
        self.class_recent = defaultdict(lambda: deque(maxlen=window))
        self.camera_recent = defaultdict(lambda: deque(maxlen=window))

    # get single image resolution it will be same for all anyways for that session image
    # make sure each session there original resolution must be used for downscalling purpose.
    def image_resolution(self, row, image):
        height, width = image.shape[:2]
        resolution = f"{width}×{height}"
        self.resolutions[resolution] += 1
        self.camera_resolutions[row["camera_id"]][resolution] += 1
        for class_id in set(row["class_ids"]):
            self.class_resolutions[class_id][resolution] += 1
            if row["camera_id"] in self.focus:
                self.focus_class_resolutions[class_id][resolution] += 1

    def image_aspectRatio(self, row, image):
        height, width = image.shape[:2]
        # compute aspect ratio as decimal method
        # compute aspect ration to show output as example 16:9 using GCD method
        divisor = math.gcd(width, height)
        ratio = f"{width // divisor}:{height // divisor}"
        self.aspects[ratio] += 1
        self.camera_aspects[row["camera_id"]][ratio] += 1

    def image_ClassID_wise_distribution(self, row):
        self.by_class.update(set(row["class_ids"]))
        self.class_by_camera[row["camera_id"]].update(set(row["class_ids"]))

    def image_Camera_wise_distribution(self, row):
        self.by_camera[row["camera_id"]] += 1

    # Use SHA256 to get exact duplicates and store the flagged images path
    def image_exactDuplicates(self, row, encoded, mask_bytes):
        signature = hashlib.sha256(encoded).digest(), hashlib.sha256(mask_bytes).digest()
        first_mask, first_row = self.rgb_reference.setdefault(signature[0], (signature[1], row))
        if first_mask != signature[1]:
            self.rgb_mask_conflicts.append({"image": str(self.raw / "images" / row["image"]),
                                            "reference": str(self.raw / "images" / first_row["image"]),
                                            "mask": str(self.raw / "annotation_masks" / row["mask"])})
        reference = self.exact_reference.setdefault(signature, row)
        if reference is row:
            return False
        match = {"image": str(self.raw / "images" / row["image"]),
                 "mask": str(self.raw / "annotation_masks" / row["mask"]),
                 "reference": str(self.raw / "images" / reference["image"]),
                 "camera_id": row["camera_id"], "class_ids": row["class_ids"],
                 "class_conflict": set(row["class_ids"]) != set(reference["class_ids"])}
        self.exact.append(match)
        return True

    def near_match(self, candidates, row, rgb, mask):
        settings = self.config["near_duplicates"]
        best = None
        for old_row, old_rgb, old_mask in candidates:
            frame_error = cv2.norm(rgb, old_rgb, cv2.NORM_L1) / rgb.size
            if frame_error > settings["max_rgb_mae"]:
                continue
            union = cv2.bitwise_or(mask, old_mask)
            area = cv2.countNonZero(union)
            iou = cv2.countNonZero(cv2.bitwise_and(mask, old_mask)) / area if area else 1.0
            if iou < settings["min_mask_iou"]:
                continue
            foreground_error = cv2.norm(rgb, old_rgb, cv2.NORM_L1, mask=union) / (3 * area) if area else 0.0
            if foreground_error > settings["max_foreground_rgb_mae"]:
                continue
            background = cv2.bitwise_not(union)
            background_area = cv2.countNonZero(background)
            background_error = (cv2.norm(rgb, old_rgb, cv2.NORM_L1, mask=background) / (3 * background_area)
                                if background_area else 0.0)
            brightness_delta = (abs(sum(cv2.mean(rgb, mask=background)[:3])
                                    - sum(cv2.mean(old_rgb, mask=background)[:3])) / 3
                                if background_area else 0.0)
            if max(background_error, brightness_delta) > settings["max_rgb_mae"]:
                continue
            if best is None or frame_error < best["rgb_mae"]:
                best = {"image": row["image"], "mask": row["mask"], "reference": old_row["image"],
                        "camera_id": row["camera_id"], "reference_camera": old_row["camera_id"],
                        "class_ids": row["class_ids"], "rgb_mae": round(frame_error, 6),
                        "foreground_rgb_mae": round(foreground_error, 6),
                        "mask_iou": round(iou, 6), "background_rgb_mae": round(background_error, 6),
                        "background_brightness_delta": round(brightness_delta, 6)}
        return best

    # How to find near duplicates classID wise
    # (use respective image's annotation_mask details of it you will get from manifest.jsonl)
    # 1. Use forground object movement
    # 2. Use image background pixel color and brightness variation
    # 3. Use for foreground object shape and pixel color variation
    def image_ClassID_wise_nearDuplicates(self, key, row, rgb, mask):
        if match := self.near_match(self.class_recent[key], row, rgb, mask):
            self.class_matches.append(match)
        self.class_recent[key].append((row, rgb, mask))

    # How to find near duplicates sensor_name wise
    # (use respective image's annotation_mask details of it you will get from manifest.jsonl)
    # 1. Use forground object movement
    # 2. Use image background pixel color and brightness variation
    # 3. Use for foreground object shape and pixel color variation
    def image_Camera_wise_nearDuplicates(self, key, row, rgb, mask):
        key = (row["camera_id"], key)
        if match := self.near_match(self.camera_recent[key], row, rgb, mask):
            self.camera_matches.append(match)
        self.camera_recent[key].append((row, rgb, mask))


    def save(self, output, problems):
        names = {class_id: value["name"] for class_id, value in self.config["classes"].items()}
        report = {
            "priority_cameras": list(self.focus),
            "frames_by_class": {i: self.by_class[i] for i in names},
            "frames_by_camera": dict(self.by_camera),
            "class_by_camera": {k: dict(v) for k, v in self.class_by_camera.items()},
            "resolution": dict(self.resolutions), "aspect_ratio": dict(self.aspects),
            "resolution_by_class": {k: dict(v) for k, v in self.class_resolutions.items()},
            "resolution_by_camera": {k: dict(v) for k, v in self.camera_resolutions.items()},
            "aspect_ratio_by_camera": {k: dict(v) for k, v in self.camera_aspects.items()},
            "exact_pairs": {"method": "SHA-256 of encoded JPEG and PNG bytes",
                            "count": len(self.exact), "by_class": membership_counts(self.exact),
                            "by_camera": dict(Counter(row["camera_id"] for row in self.exact)),
                            "matches": self.exact,
                            "same_rgb_bytes_with_different_mask": self.rgb_mask_conflicts},
            "near_duplicates_by_class": {"counts": membership_counts(self.class_matches), "matches": self.class_matches},
            "near_duplicates_by_camera": {"counts": dict(Counter(row["camera_id"] for row in self.camera_matches)),
                                          "matches": self.camera_matches},
            "near_duplicate_method": (
                "Recent equal class sets and original dimensions; camera analysis also requires the same camera. "
                "Aspect-ratio-preserving thumbnails; mask IoU checks shape and movement together. "
                "Foreground RGB, background RGB and background brightness must meet the configured thresholds."
            ),
            "near_duplicate_thresholds": self.config["near_duplicates"],
            "input_issues": problems,
        }
        save_yaml(output, "Image_characteristics.yaml", report)
        focus_counts = sum((self.class_by_camera[c] for c in self.focus), Counter())
        resolutions = {c: self.camera_resolutions[c] for c in self.focus}
        aspects = {c: self.camera_aspects[c] for c in self.focus}
        fig, axes = plt.subplots(2, 2, figsize=(14, 9), layout="constrained")
        bars(axes[0, 0], {name: focus_counts[i] for i, name in names.items()}, "Focus-camera class distribution")
        bars(axes[0, 1], {c: self.by_camera[c] for c in self.focus}, "Focus-camera frame counts")
        bars(axes[1, 0], sum(resolutions.values(), Counter()), "Focus-camera RGB resolution")
        bars(axes[1, 1], sum(aspects.values(), Counter()), "Focus-camera RGB aspect ratio")
        fig.savefig(output / "image_distributions.png", dpi=130)
        plt.close(fig)
        fig, axes = plt.subplots(2, 3, figsize=(17, 9), layout="constrained")
        for axis, matches, group, title in (
            (axes[0, 0], self.exact, "class", "Exact pairs by class"),
            (axes[0, 1], self.class_matches, "class", "Near candidates by class"),
            (axes[0, 2], resolutions, "resolution", "Resolution by camera"),
            (axes[1, 0], self.exact, "camera", "Exact pairs by camera"),
            (axes[1, 1], self.camera_matches, "camera", "Near candidates by camera"),
            (axes[1, 2], aspects, "aspect", "Aspect ratio by camera"),
        ):
            if group == "class":
                counts = membership_counts(row for row in matches if row["camera_id"] in self.focus)
                bars(axis, {name: counts.get(str(i), 0) for i, name in names.items()}, title)
            elif group == "camera":
                counts = Counter(row["camera_id"] for row in matches)
                bars(axis, {camera: counts[camera] for camera in self.focus}, title)
            else:
                stacked_counts(axis, matches, title)
        fig.savefig(output / "duplicate_and_camera_distributions.png", dpi=130)
        plt.close(fig)
        fig, ax = plt.subplots(figsize=(11, 5), layout="constrained")
        stacked_counts(ax, {names[i]: self.focus_class_resolutions[i] for i in names}, "Resolution by class")
        fig.savefig(output / "resolution_by_class.png", dpi=130)
        plt.close(fig)
        return report


def stacked_counts(ax, groups, title):
    categories = sorted({item for counts in groups.values() for item in counts})
    totals = np.zeros(len(groups))
    for item in categories:
        values = [counts[item] for counts in groups.values()]
        ax.bar(list(groups), values, bottom=totals, label=item)
        totals += values
    if categories:
        ax.legend()
    ax.set_title(title)
    ax.set_ylabel("Frames")
    ax.tick_params(axis="x", labelrotation=30)


# Store All the methods output of the class ImageQuality_analysis() within as
# .yaml file called ImageQuality_analysis.yaml and also create graphical plots
# for each of the methods results, all of them must be stored within the
# directory: /home/shoaib-ubuntu/ros2_projects/roboArm_rosws/src/roboArm_vision_MLops/dataset_analysis/{sessionID}/raw_dataset_analysis/imageQuality_analysis
class ImageQuality_analysis:
    """Summarize image quality and visible background by manifest class."""

    def __init__(self, names, blur_edge, focus):
        self.names = names
        self.blur_edge = blur_edge
        self.focus = focus
        self.focus_metrics = defaultdict(lambda: defaultdict(list))
        self.metrics = defaultdict(lambda: defaultdict(list))

    def blurImage_classID_wise_distribution(self, gray):
        return float(cv2.Laplacian(reduced(gray, self.blur_edge, cv2.INTER_AREA), cv2.CV_32F).var())

    def brightness_classID_wise_distribution(self, gray):
        return cv2.mean(gray)[0]

    def noise_classID_wise_distribution(self, gray):
        # High-frequency residual in locally flat regions is a noise proxy.
        values = gray.astype(np.float32)
        smooth = cv2.GaussianBlur(values, (5, 5), 0)
        gradient = cv2.magnitude(cv2.Sobel(smooth, cv2.CV_32F, 1, 0), cv2.Sobel(smooth, cv2.CV_32F, 0, 1))
        flat = gradient < 8
        return float(np.median(np.abs(values - smooth)[flat]) / 0.67449) if flat.any() else None

    def observe(self, camera, ids, gray, mask):
        sharpness = self.blurImage_classID_wise_distribution(gray)
        gray = reduced(gray, 512, cv2.INTER_AREA)
        mask = reduced(mask, 512, cv2.INTER_NEAREST)
        measures = {
            "Blur score · Laplacian variance": sharpness,
            "Brightness · mean grayscale": self.brightness_classID_wise_distribution(gray),
            "Noise proxy · flat-region residual": self.noise_classID_wise_distribution(gray),
        }
        background = cv2.erode(cv2.bitwise_not(mask), np.ones((3, 3), np.uint8))
        pixel_count = cv2.countNonZero(background)
        if pixel_count:
            edges = cv2.bitwise_and(cv2.Canny(gray, 80, 160), background)
            _, texture = cv2.meanStdDev(cv2.Laplacian(gray, cv2.CV_32F), mask=background)
            measures["Background edge fraction"] = cv2.countNonZero(edges) / pixel_count
            measures["Background texture · Laplacian variance"] = float(texture[0, 0] ** 2)
        for metric, value in measures.items():
            if value is not None:
                for class_id in set(ids):
                    self.metrics[metric][self.names[class_id]].append(value)
                    if camera in self.focus:
                        self.focus_metrics[metric][f"{camera} · {self.names[class_id]}"].append(value)

    def save(self, output):
        report = {"method": "Whole-frame grayscale metrics by manifest class. Background metrics use black mask pixels. "
                            "The sharpness and noise statistics are proxies and depend on texture and capture conditions.",
                  "priority_cameras": list(self.focus),
                  "focus_camera_metrics": {metric: distributions(groups) for metric, groups in self.focus_metrics.items()},
                  "blur_thumbnail_long_edge": self.blur_edge,
                  "metrics": {metric: distributions(groups) for metric, groups in self.metrics.items()}}
        save_yaml(output, "ImageQuality_analysis.yaml", report)
        fig, axes = plt.subplots(3, 2, figsize=(15, 12), layout="constrained")
        for ax, (metric, groups) in zip(axes.flat, self.metrics.items()):
            boxplot(ax, self.focus_metrics.get(metric, {}), metric)
            ax.tick_params(axis="x", labelsize=7)
        for ax in list(axes.flat)[len(self.metrics):]:
            ax.set_axis_off()
        fig.savefig(output / "quality_distributions.png", dpi=130)
        plt.close(fig)


# This will help us to decide the downscaling factor for the image so to
# cause minimum object distortion. Meaning this will help us to decide minimum
# downscaled images resolution for training the AI model or infact before that
# choosing the AI model for training over the dataset.
#
# FOCUS: on mounted camera, front 2 cameras because those will have real
# applicable/inference images, Rest two cameras was there just to bring more
# background textures for training.
#
# Store Store All the methods output of the class ObjectCharacteristics_analysis()
# within as .yaml file called ObjectCharacteristics_analysis.yml and also create
# graphical plots for each of the methods results, all of them must be stored within the
# directory: /home/shoaib-ubuntu/ros2_projects/roboArm_rosws/src/roboArm_vision_MLops/dataset_analysis/{sessionID}/raw_dataset_analysis/ObjectCharacteristics_analysis
#
# It will require to use respective image's annotation_masks.
class ObjectCharacteristics_analysis:
    """Describe object area and mask geometry attributable to a class."""

    def __init__(self, names, focus):
        self.names = names
        self.focus = focus
        self.metrics = defaultdict(lambda: defaultdict(lambda: defaultdict(list)))
        self.positions = defaultdict(lambda: defaultdict(lambda: np.zeros((20, 20), dtype=int)))
        self.geometry_skips = Counter()
        self.area_sources = Counter()

    def objectSize_classID_wise_distribution(self, class_id, camera, area):
        self.metrics["Object area · pixels"][camera][self.names[class_id]].append(area)

    # ratio of (object size/image size) --> to find how many small objects
    def relativeObjectSize_classID_wise_distribution(self, class_id, camera, area, total):
        self.metrics["Relative area · fraction of frame"][camera][self.names[class_id]].append(area / total)

    # to get size of the object
    def object_aspect_ratio_ClassID_wise_distribution(self, class_id, camera, width, height, long_edge):
        self.metrics["Mask bounding-box aspect ratio"][camera][self.names[class_id]].append(width / height)
        for edge in (320, 640, 960):
            self.metrics[f"Bounding-box short side at {edge}px long edge"][camera][self.names[class_id]].append(
                min(width, height) * min(1, edge / long_edge)
            )

    # to get major occurance of the object in the image
    # [can be used for cropping the no occurance of object spot, use heatMAP for location analysis]
    def object_position_classID_wise_distribution(self, class_id, camera, x, y):
        self.positions[camera][self.names[class_id]][min(19, int(y * 20)), min(19, int(x * 20))] += 1

    def observe(self, row, gray, mask):
        camera = row["camera_id"]
        ids = set(row["class_ids"]) - {0}
        if not ids:
            return
        instances = row.get("instances") or []
        white = cv2.countNonZero(mask)
        if not white:
            self.geometry_skips["empty_foreground_for_object_frame"] += 1
            return
        if instances:
            areas = [(entry["class_id"], entry["pixels"]) for entry in instances]
            source = "gazebo_instance_pixels"
        else:
            areas = [(int(key), value) for key, value in row.get("class_pixels", {}).items()]
            source = "manifest_class_area_proxy"
        for class_id, area in areas:
            if class_id in ids and 0 < area <= mask.size:
                self.area_sources[source] += 1
                self.objectSize_classID_wise_distribution(class_id, camera, area)
                self.relativeObjectSize_classID_wise_distribution(class_id, camera, area, mask.size)
        if len(ids) != 1 or len(instances) > 1:
            self.geometry_skips["binary_mask_cannot_attribute_geometry_per_object"] += 1
            return
        class_id, = ids
        x, y, w, h = cv2.boundingRect(mask)
        m = cv2.moments(mask, binaryImage=True)
        self.object_aspect_ratio_ClassID_wise_distribution(class_id, camera, w, h, max(mask.shape))
        self.object_position_classID_wise_distribution(class_id, camera, m["m10"] / m["m00"] / mask.shape[1],
                                                       m["m01"] / m["m00"] / mask.shape[0])
        laplacian = cv2.Laplacian(gray, cv2.CV_32F)
        _, texture = cv2.meanStdDev(laplacian, mask=mask)
        name = self.names[class_id]
        self.metrics["Foreground texture · Laplacian variance"][camera][name].append(float(texture[0, 0] ** 2))
        self.metrics["Mask shape · bounding-box fill fraction"][camera][name].append(white / (w * h))

    def save(self, output):
        report = {"priority_cameras": list(self.focus),
                  "area_sources": dict(self.area_sources), "geometry_skipped": dict(self.geometry_skips),
                  "method": "Gazebo instance pixel counts give visible object area; legacy class pixels are area proxies. "
                            "Geometry uses the binary union only for single-class frames with at most one known instance. "
                            "Projected short sides assume aspect-ratio-preserving resize without upscaling. "
                            "Heatmaps use normalized centroids with the origin at the image's upper left.",
                  "metrics_by_camera": {metric: {cam: distributions(groups) for cam, groups in cams.items()}
                                        for metric, cams in self.metrics.items()},
                  "position_heatmaps": {cam: {name: grid.tolist() for name, grid in groups.items()}
                                        for cam, groups in self.positions.items()}}
        save_yaml(output, "ObjectCharacteristics_analysis.yml", report)
        metrics = list(self.metrics)
        fig, axes = plt.subplots(max(1, math.ceil(len(metrics) / 2)), 2,
                                 figsize=(16, max(4, 3.3 * math.ceil(len(metrics) / 2))), layout="constrained")
        for ax, metric in zip(axes.flat, metrics):
            groups = {f"{cam} · {name}": values for cam in self.focus
                      for name, values in self.metrics[metric].get(cam, {}).items()}
            boxplot(ax, groups, metric)
            ax.tick_params(axis="x", labelsize=7)
        for ax in list(axes.flat)[len(metrics):]:
            ax.set_axis_off()
        if not metrics:
            axes.flat[0].set_axis_on()
            boxplot(axes.flat[0], {}, "Object metrics")
        fig.savefig(output / "object_distributions.png", dpi=130)
        plt.close(fig)

        classes = [name for class_id, name in self.names.items() if class_id != 0]
        fig, axes = plt.subplots(len(self.focus), len(classes), figsize=(16, 3 * len(self.focus)),
                                 squeeze=False, layout="constrained")
        for row, camera in zip(axes, self.focus):
            for ax, name in zip(row, classes):
                grid = self.positions.get(camera, {}).get(name)
                if grid is not None:
                    ax.imshow(grid, cmap="magma", interpolation="nearest")
                else:
                    ax.text(.5, .5, "No positions", ha="center", va="center", transform=ax.transAxes)
                ax.set_title(f"{camera} · {name}", fontsize=8)
                ax.set_xticks([])
                ax.set_yticks([])
        fig.savefig(output / "object_position_heatmaps.png", dpi=130)
        plt.close(fig)


# return list of manifest files paths
def load_all_manifest(dataset_path):
    # with manifest_path_list[0].open("r", encoding="utf-8") as file:
    #     records = [json.loads(line) for line in file if line.strip()]
    return sorted(dataset_path.glob("sessionID_*/raw_dataset/manifest.jsonl"))


# returns latest manifest file contents
def load_latest_manifest(dataset_path):
    manifests = load_all_manifest(dataset_path)
    # if latest_manifest:
    #     print(latest_manifest[128])
    return read_manifest(manifests[-1]) if manifests else []


def read_manifest(path):
    with path.open(encoding="utf-8") as stream:
        return [json.loads(line) for line in stream if line.strip()]


def export_near_duplicates(raw, matches):
    """Index flagged near-duplicate pairs and references by original path."""
    raw = raw.resolve()
    rows = []
    for match in matches.values():
        row = {**match, "image": str(raw / "images" / match["image"]),
               "mask": str(raw / "annotation_masks" / match["mask"]),
               "reference": str(raw / "images" / match["reference"])}
        for field in ("image", "mask", "reference"):
            if not Path(row[field]).is_file():
                raise FileNotFoundError(row[field])
        rows.append(row)
    write_jsonl(raw.parent / NEAR_REVIEW / FLAGGED_NEAR, rows)


def analyze(manifest_path, analysis_dir, config):
    raw = manifest_path.parent
    session = raw.parent.name
    names = {key: value["name"] for key, value in config["classes"].items()}
    focus = config.get("object_focus_cameras", ["camera5", "camera3", "camera4"])
    output = analysis_dir / session / "raw_dataset_analysis"
    characteristics = ImageCharacteristics_analysis(config, raw, focus)
    quality = ImageQuality_analysis(names, config["blur"]["long_edge"], focus)
    objects = ObjectCharacteristics_analysis(names, focus)
    issues = []
    edge = config["near_duplicates"]["thumbnail_long_edge"]

    for index, row in enumerate(read_manifest(manifest_path), 1):
        image_path = raw / "images" / row["image"]
        mask_path = raw / "annotation_masks" / row["mask"]
        ids = row["class_ids"]
        if not set(ids) <= names.keys():
            issues.append({"image": row["image"], "issue": "unknown_manifest_class"})
            continue
        if not image_path.is_file() or not mask_path.is_file():
            issues.append({"image": row["image"], "issue": "missing_image_or_mask"})
            continue
        image_bytes, mask_bytes = image_path.read_bytes(), mask_path.read_bytes()
        image = cv2.imdecode(np.frombuffer(image_bytes, np.uint8), cv2.IMREAD_COLOR)
        mask = cv2.imdecode(np.frombuffer(mask_bytes, np.uint8), cv2.IMREAD_UNCHANGED)
        if image is None or mask is None or mask.shape != image.shape[:2] or mask.dtype != np.uint8:
            issues.append({"image": row["image"], "issue": "unreadable_or_mismatched_pair"})
            continue
        if cv2.countNonZero(mask) != cv2.countNonZero(cv2.compare(mask, 255, cv2.CMP_EQ)):
            issues.append({"image": row["image"], "issue": "nonbinary_mask"})
            continue
        characteristics.image_resolution(row, image)
        characteristics.image_aspectRatio(row, image)
        characteristics.image_ClassID_wise_distribution(row)
        characteristics.image_Camera_wise_distribution(row)
        if not characteristics.image_exactDuplicates(row, image_bytes, mask_bytes):
            rgb = reduced(image, edge, cv2.INTER_AREA)
            silhouette = cv2.compare(reduced(mask, edge, cv2.INTER_AREA), 0, cv2.CMP_GT)
            key = (tuple(sorted(set(ids))), mask.shape)
            characteristics.image_ClassID_wise_nearDuplicates(key, row, rgb, silhouette)
            characteristics.image_Camera_wise_nearDuplicates(key, row, rgb, silhouette)
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        # Quality proxies use a consistent analysis scale. Object geometry uses the native mask.
        quality.observe(row["camera_id"], ids, gray, mask)
        objects.observe(row, gray, mask)
        if index % 5000 == 0:
            print(f"{session}: analyzed {index} manifest rows", flush=True)

    matches = {row["image"]: row for row in characteristics.class_matches + characteristics.camera_matches}
    export_near_duplicates(raw, matches)
    report = characteristics.save(output / "imageCharacteristics_analysis", issues)
    quality.save(output / "imageQuality_analysis")
    objects.save(output / "ObjectCharacteristics_analysis")
    print(f"{session}: {sum(report['frames_by_camera'].values())} usable pairs, "
          f"{len(issues)} input issues; reports in {output}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=CONFIG)
    parser.add_argument("--session", action="append", help="Analyze only the named session; repeat to select more.")
    options = parser.parse_args()
    path = options.config.expanduser().resolve()
    # Open the analysis_variable.yaml file and load it into Python.
    config = yaml.safe_load(path.read_text())
    if config.get("total_classes", len(config["classes"])) != len(config["classes"]):
        parser.error("total_classes must match the configured class map")
    dataset = (path.parent / Path(config.get("dataset_dir2", config["dataset_dir"])).expanduser()).resolve()
    analysis = (path.parent / Path(config.get("analysis_dir", "../dataset_analysis")).expanduser()).resolve()
    # get all session's manifest.jsonl files.
    # or
    # latest_manifestFile=load_latest_manifest(Path(data["dataset_dir2"]))
    manifests = load_all_manifest(dataset)
    if options.session:
        manifests = [manifest for manifest in manifests if manifest.parent.parent.name in options.session]
        if {manifest.parent.parent.name for manifest in manifests} != set(options.session):
            parser.error("One or more selected sessions have no raw manifest")
    if not manifests:
        parser.error(f"No session manifests found under {dataset}")
    cv2.setNumThreads(1)
    for manifest in manifests:
        analyze(manifest, analysis, config)


if __name__ == "__main__":
    main()
