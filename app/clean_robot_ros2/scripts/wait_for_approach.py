"""Wait for one successful perception-to-navigation result."""

from __future__ import annotations

import argparse
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--timeout", type=float, default=90.0)
    args = parser.parse_args()

    rclpy.init()
    node = Node("clean_robot_approach_result_waiter")
    received: list[bool] = []
    qos = QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    subscription = node.create_subscription(
        Bool,
        "/cleaning/approach_complete",
        lambda message: received.append(bool(message.data)),
        qos,
    )
    try:
        deadline = time.monotonic() + args.timeout
        while not received and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        if not received:
            raise RuntimeError("timed out waiting for /cleaning/approach_complete")
        if not received[-1]:
            raise RuntimeError("target approach reported failure")
        print("Target approach result message: success")
        return 0
    finally:
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
