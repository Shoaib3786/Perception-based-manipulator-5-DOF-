"""Shared session storage and Gazebo instance-map decoding."""
from datetime import datetime
import hashlib
import json
from pathlib import Path
from zoneinfo import ZoneInfo

import cv2
import numpy as np
import yaml

DIRECTORY = Path(__file__).resolve().parent
CONFIG = DIRECTORY / "collection.yaml"
BACKGROUND = 0


def load_config(path):
    config = yaml.safe_load(path.read_text())
    cameras = config["cameras"]
    if set(cameras) != {f"camera{i}" for i in range(1, 6)}:
        raise ValueError("Configure camera1 through camera5")
    sensors = [camera["sensor"] for camera in cameras.values()]
    if len(set(sensors)) != len(cameras) or any(
        not sensor.isascii() or not sensor.replace("_", "").isalnum() for sensor in sensors
    ):
        raise ValueError("Camera sensor names must be distinct filename components")
    topics = [camera[field] for camera in cameras.values() for field in ("topic", "labels_topic")]
    if len(set(topics)) != len(topics):
        raise ValueError("Each RGB and instance-label stream requires a distinct ROS topic")
    if any(type(camera["limit"]) is not int or camera["limit"] < 1
           for camera in cameras.values()):
        raise ValueError("Camera limits must be positive integers")
    if set(config["classes"]) != set(range(7)):
        raise ValueError("Configure class IDs 0 through 6")
    if any("gazebo_label" in entry for entry in config["classes"].values()):
        raise ValueError("Class keys must be native Gazebo labels; remove gazebo_label mappings")
    if config["classes"][BACKGROUND]["name"] != "Background_images":
        raise ValueError("Native Gazebo class 0 must be Background_images")
    if not 1 <= config["jpeg_quality"] <= 100:
        raise ValueError("JPEG quality must be in [1, 100]")
    changes = config["change_capture"]
    if type(changes["frames_per_change"]) is not int or not 1 <= changes["frames_per_change"] <= 5:
        raise ValueError("frames_per_change must be between 1 and 5 per camera")
    if min(changes[key] for key in ("joint_position_delta", "cooldown_seconds",
                                   "burst_timeout_seconds", "scene_long_edge")) <= 0:
        raise ValueError("Change capture intervals and thresholds must be positive")
    if not (0 < changes["scene_changed_fraction"] <= 1 and 0 < changes["rgb_pixel_delta"] <= 255):
        raise ValueError("Invalid visual change thresholds")
    return config


def dataset_dir(config_path, config):
    return (config_path.parent / Path(config["dataset_dir"]).expanduser()).resolve()


def session_id(capture_time):
    return capture_time.strftime("sessionID_%Y-%m-%d_%H-%M-%S")


def pair_stem(identifier, sensor, index):
    return f"{identifier}_{sensor}_{index:06d}"


def decode_panoptic(labels, config):
    """Return a binary PNG mask array and native class and instance statistics."""
    # Gazebo RGB8 label maps store the class ID in the third byte.
    class_plane = labels[:, :, 2]
    histogram = np.bincount(class_plane.ravel(), minlength=256)
    present_labels = set(np.flatnonzero(histogram))
    unknown = present_labels - config["classes"].keys()
    if unknown:
        raise ValueError(f"Unknown Gazebo class labels: {sorted(unknown)}")
    foreground = class_plane != BACKGROUND
    mask = foreground.astype(np.uint8) * 255
    class_pixels = {int(label): int(histogram[label]) for label in sorted(present_labels - {BACKGROUND})}
    pixels = labels[foreground].astype(np.uint32)
    packed = (pixels[:, 2] << 16) | (pixels[:, 1] << 8) | pixels[:, 0]
    instances, counts = np.unique(packed, return_counts=True)
    instance_pixels = [
        {"class_id": int(value) >> 16, "instance_id": int(value) & 65535, "pixels": int(count)}
        for value, count in zip(instances, counts)
    ]
    return mask, class_pixels, instance_pixels


def encode(extension, pixels, options):
    ok, encoded = cv2.imencode(extension, pixels, options)
    if not ok:
        raise RuntimeError(f"OpenCV failed to encode {extension}")
    return encoded.tobytes()


class Session:
    def __init__(self, dataset, config):
        dataset = dataset.resolve()
        now = datetime.now(ZoneInfo(config["timezone"]))
        self.id = session_id(now)
        self.directory = dataset / self.id
        self.raw = self.directory / "raw_dataset"
        self.config = config
        self.directory.mkdir(parents=True)
        (self.raw / "images").mkdir(parents=True)
        self.masks = self.raw / "annotation_masks"
        self.masks.mkdir()
        self.labels = self.raw / "instance_labels"
        self.labels.mkdir()
        self.previews = self.raw / "label_previews"
        self.preview_colors = config.get("preview_colors_bgr") or None
        if self.preview_colors:
            self.previews.mkdir()
            self.preview_colors = np.array([self.preview_colors[i] for i in range(7)], dtype=np.uint8)
        self.manifest = (self.raw / "manifest.jsonl").open("x", encoding="utf-8")

    def save_pair(self, camera, index, jpeg, mask, labels_rgb, *, stamp, class_pixels, instances, change_id):
        sensor = self.config["cameras"][camera]["sensor"]
        stem = pair_stem(self.id, sensor, index)
        image = self.raw / "images" / f"{stem}.jpg"
        mask_path = self.masks / f"{stem}.png"
        if (labels_rgb.dtype != np.uint8 or labels_rgb.shape != (*mask.shape, 3)
                or not np.array_equal(labels_rgb[:, :, 2] != BACKGROUND, mask == 255)):
            raise ValueError(f"Instance map and binary mask disagree for {stem}")
        label_path = self.labels / f"{stem}.png"
        # OpenCV writes BGR arrays. Convert so the PNG stores the native RGB label bytes.
        label_bytes = encode(".png", cv2.cvtColor(labels_rgb, cv2.COLOR_RGB2BGR),
                             [cv2.IMWRITE_PNG_COMPRESSION, 3])
        mask_bytes = encode(".png", mask, [cv2.IMWRITE_PNG_COMPRESSION, 1])
        row = {
            "camera_id": camera, "sensor_name": sensor, "image_counter": index,
            "image": image.name, "mask": mask_path.name, "change_id": change_id,
            "instance_label_map": label_path.name, "instance_label_source": "gazebo_instance_segmentation",
            "width": mask.shape[1], "height": mask.shape[0],
            "class_ids": sorted(class_pixels) or [BACKGROUND], "class_pixels": class_pixels,
            "instances": instances, "stamp": {"sec": stamp[0], "nanosec": stamp[1]},
            "rgb_sha256": hashlib.sha256(jpeg).hexdigest(),
            "annotation_source": "gazebo_instance_segmentation",
        }
        manifest_position = self.manifest.tell()
        written = []
        try:
            files = [(image, jpeg), (mask_path, mask_bytes), (label_path, label_bytes)]
            if self.preview_colors is not None:
                preview = self.preview_colors[labels_rgb[:, :, 2]]
                files.append((self.previews / label_path.name,
                              encode(".png", preview, [cv2.IMWRITE_PNG_COMPRESSION, 3])))
            for path, data in files:
                with path.open("xb") as stream:
                    written.append(path)
                    stream.write(data)
            self.manifest.write(json.dumps(row) + "\n")
            self.manifest.flush()
        except BaseException:
            for path in written:
                path.unlink()
            self.manifest.seek(manifest_position)
            self.manifest.truncate()
            raise

    def close(self):
        self.manifest.close()
