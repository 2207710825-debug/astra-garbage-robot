"""Generate YOLO segmentation samples by moving simulated floor trash."""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import random
import subprocess
import sys
import time

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import Image
import yaml

from .color_segmentation import detect_red_region


class ImageCollector(Node):
    def __init__(self, topic: str) -> None:
        super().__init__("sim_dataset_generator")
        qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.bridge = CvBridge()
        self.latest_image: np.ndarray | None = None
        self.frame_number = 0
        self.create_subscription(Image, topic, self._image_callback, qos)

    def _image_callback(self, message: Image) -> None:
        self.latest_image = self.bridge.imgmsg_to_cv2(
            message,
            desired_encoding="bgr8",
        )
        self.frame_number += 1

    def wait_for_new_image(self, previous_frame: int, timeout_sec: float) -> np.ndarray:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.latest_image is not None and self.frame_number > previous_frame:
                return self.latest_image.copy()
        raise TimeoutError("camera image was not received before timeout")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser()
    parser.add_argument("--samples", type=int, default=100)
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--output", type=Path, default=Path("datasets/sim_trash"))
    parser.add_argument("--image-topic", default="/camera/image")
    parser.add_argument("--min-area-pixels", type=float, default=30.0)
    parser.add_argument("--image-timeout", type=float, default=5.0)
    return parser


def _set_floor_trash_pose(x: float, y: float, yaw: float) -> None:
    request = (
        f'name: "floor_trash", position: {{x: {x}, y: {y}, z: 0.08}}, '
        f'orientation: {{z: {math.sin(yaw / 2.0)}, w: {math.cos(yaw / 2.0)}}}'
    )
    completed = subprocess.run(
        [
            "gz",
            "service",
            "-s",
            "/world/restaurant/set_pose",
            "--reqtype",
            "gz.msgs.Pose",
            "--reptype",
            "gz.msgs.Boolean",
            "--timeout",
            "5000",
            "--req",
            request,
        ],
        check=True,
        capture_output=True,
        text=True,
    )
    if "data: true" not in completed.stdout:
        raise RuntimeError(f"Gazebo rejected the pose request: {completed.stdout}")


def _segmentation_line(mask: np.ndarray) -> str:
    contours, _ = cv2.findContours(
        mask.astype(np.uint8),
        cv2.RETR_EXTERNAL,
        cv2.CHAIN_APPROX_SIMPLE,
    )
    if not contours:
        raise ValueError("segmentation mask contains no contour")
    contour = max(contours, key=cv2.contourArea)
    epsilon = max(1.0, 0.005 * cv2.arcLength(contour, closed=True))
    polygon = cv2.approxPolyDP(contour, epsilon, closed=True).reshape(-1, 2)
    if len(polygon) < 3:
        raise ValueError("segmentation polygon has fewer than three points")

    height, width = mask.shape
    coordinates = []
    for x, y in polygon:
        coordinates.extend((x / width, y / height))
    return "0 " + " ".join(f"{value:.6f}" for value in coordinates)


def _prepare_dataset(output: Path) -> None:
    for split in ("train", "val"):
        (output / "images" / split).mkdir(parents=True, exist_ok=True)
        (output / "labels" / split).mkdir(parents=True, exist_ok=True)


def _write_data_yaml(output: Path) -> None:
    config = {
        "path": str(output.resolve()),
        "train": "images/train",
        "val": "images/val",
        "names": {0: "floor_trash"},
    }
    (output / "data.yaml").write_text(
        yaml.safe_dump(config, sort_keys=False, allow_unicode=True),
        encoding="utf-8",
    )


def main() -> int:
    args = build_parser().parse_args(remove_ros_args(args=sys.argv)[1:])
    if args.samples <= 1:
        raise SystemExit("--samples must be greater than one")

    output = args.output.resolve()
    _prepare_dataset(output)
    randomizer = random.Random(args.seed)

    rclpy.init(args=[])
    collector = ImageCollector(args.image_topic)
    saved = 0
    attempts = 0
    max_attempts = args.samples * 4
    try:
        collector.wait_for_new_image(-1, args.image_timeout)
        while saved < args.samples and attempts < max_attempts:
            attempts += 1
            relative_x = randomizer.uniform(1.2, 2.5)
            relative_y = randomizer.uniform(-0.35, 0.35)
            yaw = randomizer.uniform(-math.pi, math.pi)
            _set_floor_trash_pose(
                x=-3.0 + relative_x,
                y=-2.2 + relative_y,
                yaw=yaw,
            )

            previous_frame = collector.frame_number
            image = collector.wait_for_new_image(previous_frame, args.image_timeout)
            region = detect_red_region(
                image,
                min_area_pixels=args.min_area_pixels,
            )
            if region is None:
                continue

            split = "val" if saved % 5 == 0 else "train"
            stem = f"sim_{saved:05d}"
            image_path = output / "images" / split / f"{stem}.jpg"
            label_path = output / "labels" / split / f"{stem}.txt"
            if not cv2.imwrite(str(image_path), image):
                raise RuntimeError(f"could not write image: {image_path}")
            label_path.write_text(
                _segmentation_line(region.mask) + "\n",
                encoding="utf-8",
            )
            saved += 1
            print(f"saved {saved}/{args.samples}: {split}/{stem}")
    finally:
        collector.destroy_node()
        rclpy.shutdown()

    if saved != args.samples:
        raise RuntimeError(f"saved only {saved}/{args.samples} samples")
    _write_data_yaml(output)
    print(f"dataset ready: {output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
