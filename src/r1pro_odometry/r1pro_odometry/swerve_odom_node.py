#!/usr/bin/env python3
"""
Swerve forward kinematics for R1 Pro's 3-wheel steering chassis.

Input:  /hdas/feedback_chassis  (sensor_msgs/JointState)
          position[:3]  = [steer_fl, steer_fr, steer_rear]  radians
          velocity[:3]  = [v_fl,     v_fr,     v_rear]      m/s (ground vel)
Output: /odometry/wheel         (nav_msgs/Odometry)
          frame_id=odom, child_frame_id=base_footprint

Kinematics:
  For each wheel i at (xi, yi) in base_footprint with steering angle θi
  and ground speed vi, the wheel's ground velocity vector in the body frame is:
       (vi cos θi, vi sin θi)
  This also equals the body-frame motion at that point:
       (vx − ω·yi, vy + ω·xi)
  Stacking two equations per wheel (6 total) gives an overdetermined system in
  (vx, vy, ω); solve by least-squares.

IMPORTANT: we do NOT broadcast the odom -> base_footprint TF. robot_localization's
EKF owns that transform (configured with publish_tf: true in ekf.yaml).
Covariance: position is untrustworthy (open-loop integration of velocity), so we
inflate pose covariance and trust twist.
"""
import math
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import JointState


def yaw_to_quat(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


class SwerveOdom(Node):
    def __init__(self):
        super().__init__("swerve_odom")

        # Ground-truth wheel XY from sensor_mounts.yaml (base_link frame,
        # essentially identical to base_footprint frame).
        self.declare_parameter("wheel_fl_x",  0.16897)
        self.declare_parameter("wheel_fl_y",  0.28)
        self.declare_parameter("wheel_fr_x",  0.16897)
        self.declare_parameter("wheel_fr_y", -0.28)
        self.declare_parameter("wheel_rr_x", -0.32703)
        self.declare_parameter("wheel_rr_y",  0.0)
        # Sign flip per-wheel in case the feedback speed convention is opposite to
        # the "positive along steer direction" convention. Flip 1.0 -> -1.0 during tuning.
        self.declare_parameter("speed_sign_fl",  1.0)
        self.declare_parameter("speed_sign_fr",  1.0)
        self.declare_parameter("speed_sign_rr",  1.0)
        # Optional steer offsets if zero-steer is not aligned with +x base_link.
        self.declare_parameter("steer_offset_fl", 0.0)
        self.declare_parameter("steer_offset_fr", 0.0)
        self.declare_parameter("steer_offset_rr", 0.0)

        self.declare_parameter("publish_rate_hz", 50.0)
        self.declare_parameter("odom_frame_id", "odom")
        self.declare_parameter("base_frame_id", "base_footprint")
        self.declare_parameter("publish_tf", False)   # EKF owns the TF

        self.wheel_xy = np.array([
            [self.get_parameter("wheel_fl_x").value, self.get_parameter("wheel_fl_y").value],
            [self.get_parameter("wheel_fr_x").value, self.get_parameter("wheel_fr_y").value],
            [self.get_parameter("wheel_rr_x").value, self.get_parameter("wheel_rr_y").value],
        ], dtype=float)
        self.speed_signs = np.array([
            self.get_parameter("speed_sign_fl").value,
            self.get_parameter("speed_sign_fr").value,
            self.get_parameter("speed_sign_rr").value,
        ], dtype=float)
        self.steer_offsets = np.array([
            self.get_parameter("steer_offset_fl").value,
            self.get_parameter("steer_offset_fr").value,
            self.get_parameter("steer_offset_rr").value,
        ], dtype=float)

        self.odom_frame = str(self.get_parameter("odom_frame_id").value)
        self.base_frame = str(self.get_parameter("base_frame_id").value)
        self.publish_tf = bool(self.get_parameter("publish_tf").value)

        # Integrated pose (in odom frame).
        self.x = 0.0
        self.y = 0.0
        self.th = 0.0
        self.last_stamp = None

        # Cached latest velocities (for timer-driven publish decoupling from feedback rate).
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.sub = self.create_subscription(
            JointState, "/hdas/feedback_chassis", self._on_feedback, qos
        )
        self.pub = self.create_publisher(Odometry, "/odometry/wheel", 10)

        self._tf_broadcaster = None
        if self.publish_tf:
            from tf2_ros import TransformBroadcaster  # lazy import
            self._tf_broadcaster = TransformBroadcaster(self)

        rate = float(self.get_parameter("publish_rate_hz").value)
        self.timer = self.create_timer(1.0 / rate, self._publish)

        # Pre-build the LS matrix rows independent of time.
        # Row layout for wheel i: [1, 0, -yi; 0, 1, xi]
        A = np.zeros((6, 3))
        for i, (xi, yi) in enumerate(self.wheel_xy):
            A[2 * i,     :] = [1.0, 0.0, -yi]
            A[2 * i + 1, :] = [0.0, 1.0,  xi]
        self._A_pinv = np.linalg.pinv(A)

        self.get_logger().info(
            f"swerve_odom started. wheels={self.wheel_xy.tolist()} "
            f"speed_signs={self.speed_signs.tolist()} publish_tf={self.publish_tf}"
        )

    def _on_feedback(self, msg: JointState):
        if len(msg.position) < 3 or len(msg.velocity) < 3:
            return
        steers = np.array(msg.position[:3], dtype=float) + self.steer_offsets
        speeds = np.array(msg.velocity[:3], dtype=float) * self.speed_signs

        # wheel ground-velocity vector in base frame (shape 3x2)
        wv = np.column_stack([speeds * np.cos(steers), speeds * np.sin(steers)])
        b = wv.flatten()  # 6

        vx, vy, wz = (self._A_pinv @ b).tolist()
        self.vx, self.vy, self.wz = vx, vy, wz

        # Integrate pose
        now_stamp = msg.header.stamp
        now = rclpy.time.Time.from_msg(now_stamp) if now_stamp.sec or now_stamp.nanosec \
            else self.get_clock().now()
        if self.last_stamp is not None:
            dt = (now - self.last_stamp).nanoseconds * 1e-9
            if 0.0 < dt < 0.2:  # guard against huge jumps
                c, s = math.cos(self.th), math.sin(self.th)
                self.x += (vx * c - vy * s) * dt
                self.y += (vx * s + vy * c) * dt
                self.th += wz * dt
        self.last_stamp = now

    def _publish(self):
        now = self.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation = yaw_to_quat(self.th)
        odom.twist.twist.linear.x = self.vx
        odom.twist.twist.linear.y = self.vy
        odom.twist.twist.angular.z = self.wz

        # Pose covariance: large (we're open-loop integrating).
        pose_cov = [0.0] * 36
        for idx, val in ((0, 0.1), (7, 0.1), (14, 1e6), (21, 1e6), (28, 1e6), (35, 0.15)):
            pose_cov[idx] = val
        odom.pose.covariance = pose_cov

        # Twist covariance: small (velocity is where we trust wheel kinematics).
        twist_cov = [0.0] * 36
        for idx, val in ((0, 0.01), (7, 0.01), (14, 1e6), (21, 1e6), (28, 1e6), (35, 0.02)):
            twist_cov[idx] = val
        odom.twist.covariance = twist_cov
        self.pub.publish(odom)

        if self._tf_broadcaster is not None:
            from geometry_msgs.msg import TransformStamped
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            t.transform.rotation = odom.pose.pose.orientation
            self._tf_broadcaster.sendTransform(t)


def main():
    rclpy.init()
    n = SwerveOdom()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
