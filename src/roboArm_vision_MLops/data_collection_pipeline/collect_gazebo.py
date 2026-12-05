"""Run an interactive ROS 2 node that collects one five-camera session."""
import argparse
from collections import Counter, OrderedDict
import os
from pathlib import Path
import select
import sys
import tempfile
import termios
import time
import tty

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import Image, JointState

from capture_changes import CaptureChanges

from dataset_capture import CONFIG, Session, dataset_dir, decode_panoptic, encode, load_config


class GazeboCollector(Node):
    def __init__(self, dataset, config):
        super().__init__("roboarm_session_collector")
        self.dataset = dataset
        self.config = config
        self.bridge = CvBridge()
        self.session = None
        self.counts = Counter(dict.fromkeys(config["cameras"], 0))
        self.limits = {name: camera["limit"] for name, camera in config["cameras"].items()}
        self.complete = False
        self.last_seen = {}
        self.pending = {name: (OrderedDict(), OrderedDict()) for name in self.limits}
        self.changes = CaptureChanges(config["change_capture"])
        self.create_subscription(JointState, config["change_capture"]["joint_topic"],
                                 self.on_joint_state, qos_profile_sensor_data)
        for name, camera in config["cameras"].items():
            for stream, field in enumerate(("topic", "labels_topic")):
                self.create_subscription(
                    Image, camera[field],
                    lambda message, name=name, stream=stream: self.receive(message, name, stream),
                    qos_profile_sensor_data,
                )

    def start_capture(self):
        if self.session is None:
            self.session = Session(self.dataset, self.config)
            self.get_logger().info(f"Collecting into {self.session.directory}")
            missing = [camera[field] for camera in self.config["cameras"].values()
                       for field in ("topic", "labels_topic")
                       if self.count_publishers(camera[field]) == 0]
            if missing:
                self.get_logger().warning("Waiting for publishers on " + ", ".join(missing))

    def on_joint_state(self, message):
        if self.session is not None:
            self.changes.observe_joints(message.name, message.position)

    def receive(self, message, camera, stream):
        if self.session is None or self.counts[camera] >= self.limits[camera]:
            return
        stamp = message.header.stamp
        key = (stamp.sec, stamp.nanosec)
        if camera in self.last_seen and key <= self.last_seen[camera]:
            return
        queues = self.pending[camera]
        partner = queues[1 - stream].pop(key, None)
        if partner is None:
            queue = queues[stream]
            queue[key] = message
            if len(queue) > 8:
                queue.popitem(last=False)
            return
        rgb, labels_message = (message, partner) if stream == 0 else (partner, message)
        self.capture(rgb, labels_message, camera, key)
        self.last_seen[camera] = key
        if self.counts[camera] == self.limits[camera]:
            for queue in queues:
                queue.clear()

    def capture(self, rgb, labels_message, camera, key):
        frame = self.bridge.imgmsg_to_cv2(rgb, desired_encoding="bgr8")
        if labels_message.encoding != "rgb8":
            raise ValueError(f"{camera} expected Gazebo RGB8 label bytes, got {labels_message.encoding}")
        labels = self.bridge.imgmsg_to_cv2(labels_message, desired_encoding="passthrough")
        if frame.shape != labels.shape:
            raise ValueError(f"{camera} RGB and instance map dimensions differ")
        available = {name for name, limit in self.limits.items() if self.counts[name] < limit}
        change_id = self.changes.observe_frame(camera, frame, labels, time.monotonic(), available)
        if change_id is None:
            return
        mask, class_pixels, instances = decode_panoptic(labels, self.config)
        jpeg = encode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.config["jpeg_quality"]])
        index = self.counts[camera] + 1
        self.session.save_pair(camera, index, jpeg, mask, labels, stamp=key,
                               class_pixels=class_pixels, instances=instances, change_id=change_id)
        self.counts[camera] = index
        if index == self.limits[camera]:
            self.get_logger().info(f"{camera} reached {index} pairs")
        self.complete = self.counts == self.limits


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=CONFIG)
    parser.add_argument("--dataset", type=Path)
    parser.add_argument("--smoke-test", action="store_true", help="Collect a few pairs per camera into a temporary directory")
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if not sys.stdin.isatty():
        parser.error("Run in a terminal and focus it to press p")
    config_path = args.config.expanduser()
    config = load_config(config_path)
    dataset = args.dataset.expanduser() if args.dataset else dataset_dir(config_path, config)
    if args.smoke_test:
        limit = config["smoke_test_limit"]
        if type(limit) is not int or limit < 1:
            parser.error("smoke_test_limit must be a positive integer")
        for camera in config["cameras"].values():
            camera["limit"] = limit
        if args.dataset is None:
            dataset = Path(tempfile.mkdtemp(prefix="roboarm-collection-test-"))
        print(f"Smoke test dataset directory: {dataset}", flush=True)
    cv2.setNumThreads(1)
    terminal = sys.stdin.fileno()
    settings = termios.tcgetattr(terminal)
    rclpy.init()
    node = None
    try:
        node = GazeboCollector(dataset, config)
        tty.setcbreak(terminal)
        node.get_logger().info("Press p to arm capture, then move the robot or change the scene. Press q to stop.")
        while rclpy.ok() and not node.complete:
            if select.select([terminal], [], [], 0)[0]:
                key = os.read(terminal, 1)
                if key == b"p":
                    node.start_capture()
                elif key in (b"q", b""):
                    break
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        termios.tcsetattr(terminal, termios.TCSADRAIN, settings)
        try:
            if node is not None and node.session is not None:
                node.session.close()
                status = "complete" if node.complete else "incomplete"
                print(f"Session {status} | {dict(node.counts)}", flush=True)
        finally:
            if node is not None:
                node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
