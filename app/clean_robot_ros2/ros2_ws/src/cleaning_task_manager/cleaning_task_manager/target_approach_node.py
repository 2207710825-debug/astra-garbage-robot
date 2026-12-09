"""Transform a perceived target into a safe Nav2 approach goal."""

from __future__ import annotations

import math

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PointStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Bool, String
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener

from cleaning_interfaces.msg import CleaningTarget


class TargetApproachNode(Node):
    def __init__(self) -> None:
        super().__init__("target_approach_node")
        self.declare_parameter("target_topic", "/cleaning/target")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("stand_off_m", 0.65)
        self.declare_parameter("minimum_confidence", 0.1)

        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._complete_pub = self.create_publisher(
            Bool,
            "/cleaning/approach_complete",
            latched_qos,
        )
        self._state_pub = self.create_publisher(
            String,
            "/cleaning/task_state",
            latched_qos,
        )
        self.create_subscription(
            CleaningTarget,
            str(self.get_parameter("target_topic").value),
            self._target_callback,
            10,
        )

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self._pending_target: CleaningTarget | None = None
        self._retry_after_ns = 0
        self._state = "waiting_for_target"
        self._timer = self.create_timer(0.2, self._try_send_goal)
        self._publish_state(self._state)

    def _publish_state(self, state: str) -> None:
        self._state = state
        message = String()
        message.data = state
        self._state_pub.publish(message)
        self.get_logger().info(state)

    def _target_callback(self, target: CleaningTarget) -> None:
        if self._state not in ("waiting_for_target", "waiting_for_nav2"):
            return
        if not target.has_3d_pose:
            return
        if target.confidence < float(self.get_parameter("minimum_confidence").value):
            return
        self._pending_target = target

    def _try_send_goal(self) -> None:
        if self._state not in ("waiting_for_target", "waiting_for_nav2"):
            return
        if self._pending_target is None:
            return
        if self.get_clock().now().nanoseconds < self._retry_after_ns:
            return
        if not self._nav_client.server_is_ready():
            return

        target = self._pending_target
        map_frame = str(self.get_parameter("map_frame").value)
        base_frame = str(self.get_parameter("base_frame").value)
        camera_point = PointStamped()
        camera_point.header.frame_id = target.header.frame_id
        camera_point.header.stamp = Time().to_msg()
        camera_point.point.x = target.pose.position.x
        camera_point.point.y = target.pose.position.y
        camera_point.point.z = target.pose.position.z

        try:
            camera_transform = self._tf_buffer.lookup_transform(
                map_frame,
                camera_point.header.frame_id,
                Time(),
            )
            target_map = do_transform_point(camera_point, camera_transform)
            base_transform = self._tf_buffer.lookup_transform(
                map_frame,
                base_frame,
                Time(),
            )
        except TransformException:
            return

        robot_x = base_transform.transform.translation.x
        robot_y = base_transform.transform.translation.y
        delta_x = target_map.point.x - robot_x
        delta_y = target_map.point.y - robot_y
        target_distance = math.hypot(delta_x, delta_y)
        if target_distance < 1e-3:
            self._finish(False, "target_position_invalid")
            return

        stand_off = float(self.get_parameter("stand_off_m").value)
        travel_distance = max(0.0, target_distance - stand_off)
        direction_x = delta_x / target_distance
        direction_y = delta_y / target_distance
        yaw = math.atan2(delta_y, delta_x)

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = map_frame
        goal.pose.header.stamp = Time().to_msg()
        goal.pose.pose.position.x = robot_x + direction_x * travel_distance
        goal.pose.pose.position.y = robot_y + direction_y * travel_distance
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self._publish_state("sending_approach_goal")
        future = self._nav_client.send_goal_async(goal)
        future.add_done_callback(self._goal_response_callback)

    def _goal_response_callback(self, future) -> None:
        goal_handle = future.result()
        if not goal_handle.accepted:
            self._retry_after_ns = self.get_clock().now().nanoseconds + 2_000_000_000
            self._publish_state("waiting_for_nav2")
            return
        self._publish_state("approaching_target")
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._result_callback)

    def _result_callback(self, future) -> None:
        result = future.result()
        succeeded = result.status == GoalStatus.STATUS_SUCCEEDED
        self._finish(
            succeeded,
            "approach_succeeded" if succeeded else f"approach_failed_status_{result.status}",
        )

    def _finish(self, succeeded: bool, state: str) -> None:
        self._publish_state(state)
        message = Bool()
        message.data = succeeded
        self._complete_pub.publish(message)


def main() -> None:
    rclpy.init()
    node = TargetApproachNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
