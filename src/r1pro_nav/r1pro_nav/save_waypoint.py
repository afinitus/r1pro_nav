#!/usr/bin/env python3
"""
ros2 run r1pro_nav save_waypoint <name>

Reads the current AMCL pose and appends/overwrites the named waypoint in
the SOURCE r1pro_nav/config/waypoints.yaml (so the next `colcon build` picks it up).
If the source path cannot be auto-detected, falls back to writing next to the
installed copy and prints instructions.
"""
import math
import os
import sys

import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy


def quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    # Standard ZYX yaw extraction.
    t3 = 2.0 * (w * z + x * y)
    t4 = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(t3, t4)


def find_source_waypoints_yaml() -> str:
    """
    Best-effort location of the SOURCE waypoints.yaml.
    Order:
      1. $R1PRO_WAYPOINTS_YAML env var
      2. ~/r1pro_nav_ws/src/r1pro_nav/config/waypoints.yaml
      3. install share copy (as fallback, but then the user must copy back)
    """
    env = os.environ.get("R1PRO_WAYPOINTS_YAML")
    if env and os.path.exists(env):
        return env
    cand = os.path.expanduser("~/r1pro_nav_ws/src/r1pro_nav/config/waypoints.yaml")
    if os.path.exists(cand):
        return cand
    try:
        from ament_index_python.packages import get_package_share_directory

        share = get_package_share_directory("r1pro_nav")
        return os.path.join(share, "config", "waypoints.yaml")
    except Exception:
        raise FileNotFoundError("Could not locate waypoints.yaml")


class SaveWaypoint(Node):
    def __init__(self, name: str):
        super().__init__("r1pro_save_waypoint")
        self.name = name
        self.got = False

        qos = QoSProfile(depth=1)
        qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
        qos.reliability = QoSReliabilityPolicy.RELIABLE

        self.sub = self.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose", self._on_pose, qos
        )
        self.get_logger().info(
            "Subscribed to /amcl_pose (TRANSIENT_LOCAL). Waiting up to 10s for a pose…"
        )
        # Fallback timer in case latched msg hasn't arrived.
        self._deadline = self.create_timer(10.0, self._timeout)

    def _timeout(self):
        if not self.got:
            self.get_logger().error(
                "No /amcl_pose received. Is AMCL running? Try a 2D Pose Estimate in RViz first."
            )
            rclpy.shutdown()
            sys.exit(2)

    def _on_pose(self, msg: PoseWithCovarianceStamped):
        if self.got:
            return
        self.got = True
        p = msg.pose.pose
        yaw = quat_to_yaw(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)
        self.get_logger().info(
            f"Pose captured: x={p.position.x:.3f}, y={p.position.y:.3f}, yaw={math.degrees(yaw):.1f}°"
        )

        yaml_path = find_source_waypoints_yaml()
        data = {}
        if os.path.exists(yaml_path):
            with open(yaml_path, "r") as f:
                data = yaml.safe_load(f) or {}
        data.setdefault("waypoints", {})
        data["waypoints"][self.name] = {
            "x": round(p.position.x, 3),
            "y": round(p.position.y, 3),
            "yaw": round(yaw, 4),
        }
        with open(yaml_path, "w") as f:
            yaml.safe_dump(data, f, sort_keys=False, default_flow_style=False)
        self.get_logger().info(f"Saved '{self.name}' to {yaml_path}")
        if "install/" in yaml_path:
            self.get_logger().warn(
                "Note: this wrote to the install share copy. "
                "Copy it back to src/r1pro_nav/config/ and `colcon build` to persist across rebuilds."
            )
        rclpy.shutdown()


def main():
    if len(sys.argv) < 2:
        print("Usage: ros2 run r1pro_nav save_waypoint <name>", file=sys.stderr)
        sys.exit(2)
    rclpy.init()
    try:
        node = SaveWaypoint(sys.argv[1])
        rclpy.spin(node)
    finally:
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
