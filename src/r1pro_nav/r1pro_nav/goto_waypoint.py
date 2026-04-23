#!/usr/bin/env python3
"""
ros2 run r1pro_nav goto <waypoint_name>

Drives the robot to a named waypoint from r1pro_nav/config/waypoints.yaml
via the /navigate_to_pose Nav2 action.
"""
import math
import os
import sys

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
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
        raise ValueError(f"{yaml_path} does not contain a non-empty 'waypoints' mapping")
    return wps


class GotoClient(Node):
    def __init__(self, name: str):
        super().__init__("r1pro_goto")
        share = get_package_share_directory("r1pro_nav")
        wps = load_waypoints(os.path.join(share, "config", "waypoints.yaml"))
        if name not in wps:
            self.get_logger().error(
                f"Unknown waypoint '{name}'. Available: {sorted(wps.keys())}"
            )
            sys.exit(1)
        wp = wps[name]
        x = float(wp["x"])
        y = float(wp["y"])
        yaw = float(wp["yaw"])

        self.client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.get_logger().info("Waiting for /navigate_to_pose action server…")
        if not self.client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("navigate_to_pose action server not available.")
            sys.exit(2)

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        qz, qw = yaw_to_quat_zw(yaw)
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        self.get_logger().info(
            f"Going to '{name}' at ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f} deg)"
        )
        send_future = self.client.send_goal_async(goal, feedback_callback=self._on_feedback)
        rclpy.spin_until_future_complete(self, send_future)
        handle = send_future.result()
        if handle is None or not handle.accepted:
            self.get_logger().error("Goal was rejected by the action server.")
            sys.exit(3)

        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        status = result_future.result().status
        # 4 == STATUS_SUCCEEDED
        if status == 4:
            self.get_logger().info("Arrived.")
            sys.exit(0)
        else:
            self.get_logger().error(f"Navigation failed with status {status}.")
            sys.exit(4)

    def _on_feedback(self, feedback_msg):
        fb = feedback_msg.feedback
        try:
            dist = fb.distance_remaining
            rem = fb.estimated_time_remaining.sec
            self.get_logger().info(
                f"   ... {dist:.2f} m remaining, ~{rem}s ETA",
                throttle_duration_sec=2.0,
            )
        except Exception:
            pass


def main():
    if len(sys.argv) < 2:
        print("Usage: ros2 run r1pro_nav goto <waypoint_name>", file=sys.stderr)
        sys.exit(2)
    rclpy.init()
    try:
        GotoClient(sys.argv[1])
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
