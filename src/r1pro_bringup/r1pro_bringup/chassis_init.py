#!/usr/bin/env python3
"""
One-shot node: publish acceleration limits on /motion_target/chassis_acc_limit and
release the parking brake on /motion_target/brake_mode, then exit.

Conservative starting values (safe for first autonomous runs):
  linear.x  = 0.5 m/s^2
  linear.y  = 0.5 m/s^2
  angular.z = 0.8 rad/s^2
Brake mode: false (so cmd_vel can actually move the chassis).

Run at startup from full_stack.launch.py.
"""
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool


class ChassisInit(Node):
    def __init__(self):
        super().__init__("chassis_init")
        self.declare_parameter("linear_x_accel", 0.5)
        self.declare_parameter("linear_y_accel", 0.5)
        self.declare_parameter("angular_z_accel", 0.8)
        self.declare_parameter("accel_topic", "/motion_target/chassis_acc_limit")
        self.declare_parameter("brake_topic", "/motion_target/brake_mode")
        self.declare_parameter("repeat", 3)  # publish a few times to defeat discovery races
        self.declare_parameter("interval_sec", 0.2)

        ax = float(self.get_parameter("linear_x_accel").value)
        ay = float(self.get_parameter("linear_y_accel").value)
        az = float(self.get_parameter("angular_z_accel").value)
        accel_topic = str(self.get_parameter("accel_topic").value)
        brake_topic = str(self.get_parameter("brake_topic").value)
        repeat = int(self.get_parameter("repeat").value)
        interval = float(self.get_parameter("interval_sec").value)

        accel_pub = self.create_publisher(Twist, accel_topic, 10)
        brake_pub = self.create_publisher(Bool, brake_topic, 10)

        msg = Twist()
        msg.linear.x = ax
        msg.linear.y = ay
        msg.angular.z = az
        brake = Bool()
        brake.data = False

        self.get_logger().info(
            f"Publishing accel_limit=({ax}, {ay}, {az}) and brake=False "
            f"({repeat}x, every {interval}s)."
        )
        for i in range(repeat):
            accel_pub.publish(msg)
            brake_pub.publish(brake)
            time.sleep(interval)
        self.get_logger().info("chassis_init done.")


def main():
    rclpy.init()
    try:
        ChassisInit()
    finally:
        try:
            rclpy.shutdown()
        except Exception:
            pass
    sys.exit(0)


if __name__ == "__main__":
    main()
