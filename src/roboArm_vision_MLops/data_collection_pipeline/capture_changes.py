"""Coalesce robot or visual scene changes into bounded multi-camera captures."""
from collections import Counter
import math

import cv2


class CaptureChanges:
    def __init__(self, config):
        self.config = config
        self.joints = None
        self.joint_reference = None
        self.scene_reference = {}
        self.last_event = None
        self.last_activity = None
        self.served = Counter()
        self.event_id = 0

    def observe_joints(self, names, positions):
        if not names or len(names) != len(positions) or not all(map(math.isfinite, positions)):
            return
        self.joints = dict(zip(names, positions))
        if self.joint_reference is None:
            self.joint_reference = self.joints

    def observe_frame(self, camera, rgb, labels, now, available):
        settings = self.config
        height, width = rgb.shape[:2]
        scale = min(1, settings["scene_long_edge"] / max(width, height))
        dimensions = max(1, round(width * scale)), max(1, round(height * scale))
        current = (cv2.resize(rgb, dimensions, interpolation=cv2.INTER_AREA),
                   cv2.resize(labels[:, :, 2], dimensions, interpolation=cv2.INTER_NEAREST))
        reference = self.scene_reference.setdefault(camera, current)
        joint_changed = self.joints is not None and (
            self.joints.keys() != self.joint_reference.keys()
            or any(abs(position - self.joint_reference[name]) >= settings["joint_position_delta"]
                   for name, position in self.joints.items())
        )
        old_rgb, old_labels = reference
        scene_changed = current[0].shape != old_rgb.shape
        if not scene_changed:
            # Require a meaningful change in class pixels or RGB appearance across the view.
            appearance_changed = (cv2.absdiff(current[0], old_rgb) >= settings["rgb_pixel_delta"]).any(axis=2)
            scene_changed = ((current[1] != old_labels) | appearance_changed).mean() >= settings["scene_changed_fraction"]
        changed = joint_changed or scene_changed
        if self.last_event is not None:
            limit = settings["frames_per_change"]
            active = (now - self.last_event < settings["burst_timeout_seconds"]
                      and any(self.served[name] < limit for name in available))
            if active or now - self.last_activity < settings["cooldown_seconds"]:
                if changed:
                    self.last_activity = now
                if joint_changed:
                    self.joint_reference = self.joints
                if scene_changed:
                    self.scene_reference[camera] = current
                if active and self.served[camera] < limit:
                    self.served[camera] += 1
                    return self.event_id
                return None

        if not changed:
            return None

        self.scene_reference[camera] = current
        self.joint_reference = self.joints
        self.last_event = now
        self.last_activity = now
        self.served = Counter({camera: 1})
        self.event_id += 1
        return self.event_id
