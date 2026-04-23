#!/usr/bin/env python3
"""
ros2 run r1pro_nav goto_sequence <wp1> <wp2> ...

Follows a list of named waypoints in order via /follow_waypoints (Nav2).
"""
import math
import os
import sys

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowWaypoints
from rclpy.action import ActionClient
from rclpy.node import Node


def yaw_to_quat_zw(yaw: float):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def load_waypoints(yaml_path: str):
    if not os.path.exists(yaml_path):
        raise FileNotFoundError(f"waypoints.yaml not found at {yaml_path}")
    with open(yaml_path, "r") as f:
        data = yaml.safe_load(f)
    wps = data.get("waypoints") if data else None
    if not wps:
        raise ValueError(f"{yaml_path} is missing a 'waypoints' mapping")
    return wps


class Runner(Node):
    def __init__(self, names):
        super().__init__("r1pro_goto_sequence")
        share = get_package_share_directory("r1pro_nav")
        wps = load_waypoints(os.path.join(share, "config", "waypoints.yaml"))
        missing = [n for n in names if n not in wps]
        if missing:
            self.get_logger().error(
                f"Unknown waypoints: {missing}. Available: {sorted(wps.keys())}"
            )
            sys.exit(1)

        poses = []
        for n in names:
            wp = wps[n]
            p = PoseStamped()
            p.header.frame_id = "map"
            p.header.stamp = self.get_clock().now().to_msg()
            p.pose.position.x = float(wp["x"])
            p.pose.position.y = float(wp["y"])
            qz, qw = yaw_to_quat_zw(float(wp["yaw"]))
            p.pose.orientation.z = qz
            p.pose.orientation.w = qw
            poses.append(p)

        client = ActionClient(self, FollowWaypoints, "follow_waypoints")
        self.get_logger().info("Waiting for /follow_waypoints action server…")
        if not client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("follow_waypoints action server not available.")
            sys.exit(2)

        goal = FollowWaypoints.Goal()
        goal.poses = poses
        self.get_logger().info(
            f"Following waypoints: {' -> '.join(names)}"
        )

        send_future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        handle = send_future.result()
        if handle is None or not handle.accepted:
            self.get_logger().error("Goal rejected.")
            sys.exit(3)

        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result().result
        missed = list(result.missed_waypoints)
        if missed:
            self.get_logger().warn(f"Missed waypoints (indices): {missed}")
            sys.exit(4)
        self.get_logger().info("Sequence complete.")
        sys.exit(0)


def main():
    if len(sys.argv) < 2:
        print(
            "Usage: ros2 run r1pro_nav goto_sequence <wp1> [<wp2> ...]",
            file=sys.stderr,
        )
        sys.exit(2)
    rclpy.init()
    try:
        Runner(sys.argv[1:])
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
