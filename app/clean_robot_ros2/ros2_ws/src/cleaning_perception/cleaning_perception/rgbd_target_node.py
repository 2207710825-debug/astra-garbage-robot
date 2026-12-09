"""Publish a 3D CleaningTarget from synchronized Gazebo RGB-D messages."""

from __future__ import annotations

import cv2
from cv_bridge import CvBridge
from message_filters import ApproximateTimeSynchronizer, Subscriber
import numpy as np
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image

from clean_robot.camera_geometry import (
    CameraIntrinsics,
    GeometryError,
    estimate_target_from_mask,
)
from cleaning_interfaces.msg import CleaningTarget

from .color_segmentation import detect_red_region
from .yolo_segmentation import detect_yolo_region


class RgbdTargetNode(Node):
    def __init__(self) -> None:
        super().__init__("rgbd_target_node")
        self.declare_parameter("rgb_topic", "/camera/image")
        self.declare_parameter("depth_topic", "/camera/depth_image")
        self.declare_parameter("camera_info_topic", "/camera/camera_info")
        self.declare_parameter("target_topic", "/cleaning/target")
        self.declare_parameter("debug_topic", "/cleaning/debug_image")
        self.declare_parameter("target_class", "floor_trash")
        self.declare_parameter("target_id", "sim_floor_trash")
        self.declare_parameter("optical_frame", "camera_optical_frame")
        self.declare_parameter("min_area_pixels", 50.0)
        self.declare_parameter("integer_depth_scale", 0.001)
        self.declare_parameter("backend", "color")
        self.declare_parameter("model_path", "")
        self.declare_parameter("model_confidence", 0.25)
        self.declare_parameter("model_imgsz", 640)
        self.declare_parameter(
            "model_device",
            "",
            ParameterDescriptor(dynamic_typing=True),
        )

        self._backend = str(self.get_parameter("backend").value).lower()
        self._model = None
        if self._backend == "yolo":
            model_path = str(self.get_parameter("model_path").value)
            if not model_path:
                raise RuntimeError("model_path is required when backend=yolo")
            from ultralytics import YOLO

            self._model = YOLO(model_path)
        elif self._backend != "color":
            raise RuntimeError("backend must be 'color' or 'yolo'")

        qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._bridge = CvBridge()
        self._target_pub = self.create_publisher(
            CleaningTarget,
            str(self.get_parameter("target_topic").value),
            10,
        )
        self._debug_pub = self.create_publisher(
            Image,
            str(self.get_parameter("debug_topic").value),
            10,
        )

        self._rgb_sub = Subscriber(
            self,
            Image,
            str(self.get_parameter("rgb_topic").value),
            qos_profile=qos,
        )
        self._depth_sub = Subscriber(
            self,
            Image,
            str(self.get_parameter("depth_topic").value),
            qos_profile=qos,
        )
        self._info_sub = Subscriber(
            self,
            CameraInfo,
            str(self.get_parameter("camera_info_topic").value),
            qos_profile=qos,
        )
        self._synchronizer = ApproximateTimeSynchronizer(
            [self._rgb_sub, self._depth_sub, self._info_sub],
            queue_size=10,
            slop=0.15,
        )
        self._synchronizer.registerCallback(self._rgbd_callback)
        self.get_logger().info(f"RGB-D target perception is ready: backend={self._backend}")

    def _detect_region(self, image_bgr: np.ndarray):
        min_area_pixels = float(self.get_parameter("min_area_pixels").value)
        if self._backend == "color":
            return detect_red_region(
                image_bgr,
                min_area_pixels=min_area_pixels,
            )

        model_device = self.get_parameter("model_device").value
        return detect_yolo_region(
            self._model,
            image_bgr,
            target_class=str(self.get_parameter("target_class").value),
            confidence=float(self.get_parameter("model_confidence").value),
            imgsz=int(self.get_parameter("model_imgsz").value),
            device=None if model_device in (None, "", -1) else str(model_device),
            min_area_pixels=min_area_pixels,
        )

    def _rgbd_callback(
        self,
        rgb_msg: Image,
        depth_msg: Image,
        camera_info: CameraInfo,
    ) -> None:
        try:
            image_bgr = self._bridge.imgmsg_to_cv2(rgb_msg, desired_encoding="bgr8")
            depth_image = self._bridge.imgmsg_to_cv2(
                depth_msg,
                desired_encoding="passthrough",
            )
        except Exception as exc:  # CvBridge exposes backend-specific exceptions.
            self.get_logger().error(f"Image conversion failed: {exc}")
            return

        region = self._detect_region(image_bgr)
        if region is None:
            return

        intrinsics = CameraIntrinsics(
            fx=float(camera_info.k[0]),
            fy=float(camera_info.k[4]),
            cx=float(camera_info.k[2]),
            cy=float(camera_info.k[5]),
        )
        depth_array = np.asarray(depth_image)
        depth_scale = (
            1.0
            if np.issubdtype(depth_array.dtype, np.floating)
            else float(self.get_parameter("integer_depth_scale").value)
        )

        target = CleaningTarget()
        target.header = rgb_msg.header
        target.header.frame_id = str(self.get_parameter("optical_frame").value)
        target.target_id = str(self.get_parameter("target_id").value)
        target.class_name = str(self.get_parameter("target_class").value)
        target.task_type = CleaningTarget.TASK_PICK
        target.confidence = region.confidence
        target.roi.x_offset = region.x
        target.roi.y_offset = region.y
        target.roi.width = region.width
        target.roi.height = region.height
        target.roi.do_rectify = False
        target.pose.orientation.w = 1.0

        try:
            estimate = estimate_target_from_mask(
                depth_array,
                region.mask,
                intrinsics,
                depth_scale=depth_scale,
                min_depth_m=0.15,
                max_depth_m=8.0,
            )
        except GeometryError as exc:
            target.has_3d_pose = False
            self.get_logger().warning(f"Detected 2D target without valid depth: {exc}")
        else:
            target.has_3d_pose = True
            target.pose.position.x = estimate.position_x_m
            target.pose.position.y = estimate.position_y_m
            target.pose.position.z = estimate.position_z_m

        self._target_pub.publish(target)

        debug_image = image_bgr.copy()
        green_overlay = debug_image.copy()
        green_overlay[region.mask] = (0, 255, 0)
        debug_image = cv2.addWeighted(debug_image, 0.7, green_overlay, 0.3, 0.0)
        cv2.rectangle(
            debug_image,
            (region.x, region.y),
            (region.x + region.width, region.y + region.height),
            (0, 255, 0),
            2,
        )
        debug_msg = self._bridge.cv2_to_imgmsg(debug_image, encoding="bgr8")
        debug_msg.header = rgb_msg.header
        self._debug_pub.publish(debug_msg)


def main() -> None:
    rclpy.init()
    node = RgbdTargetNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
