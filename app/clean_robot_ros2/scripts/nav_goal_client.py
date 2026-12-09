"""Send one Nav2 goal and fail unless the action reports success."""

from __future__ import annotations

import argparse

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser()
    parser.add_argument("--x", type=float, required=True)
    parser.add_argument("--y", type=float, required=True)
    parser.add_argument("--yaw-z", type=float, default=0.0)
    parser.add_argument("--yaw-w", type=float, default=1.0)
    parser.add_argument("--server-timeout", type=float, default=30.0)
    parser.add_argument("--result-timeout", type=float, default=90.0)
    return parser


def main() -> int:
    args = build_parser().parse_args()
    rclpy.init()
    node = Node("clean_robot_nav_goal_client")
    client = ActionClient(node, NavigateToPose, "/navigate_to_pose")

    try:
        if not client.wait_for_server(timeout_sec=args.server_timeout):
            raise RuntimeError("Nav2 navigate_to_pose action server is unavailable")

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x = args.x
        goal.pose.pose.position.y = args.y
        goal.pose.pose.orientation.z = args.yaw_z
        goal.pose.pose.orientation.w = args.yaw_w

        send_future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, send_future, timeout_sec=10.0)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError("Nav2 rejected the navigation goal")

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(
            node,
            result_future,
            timeout_sec=args.result_timeout,
        )
        wrapped_result = result_future.result()
        if wrapped_result is None:
            goal_handle.cancel_goal_async()
            raise RuntimeError("Nav2 goal timed out")
        if wrapped_result.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(
                f"Nav2 goal finished with status {wrapped_result.status}, expected "
                f"{GoalStatus.STATUS_SUCCEEDED}"
            )

        print(f"Nav2 goal succeeded: x={args.x:.3f}, y={args.y:.3f}")
        return 0
    finally:
        client.destroy()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
