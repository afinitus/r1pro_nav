#!/usr/bin/env python3
"""
Battery gate — pre-flight check for the full-stack launch.

Subscribes briefly to /hdas/bms (hdas_msg/Bms) and exits 0 if the battery level
(`capital`) is at or above a threshold, or exits non-zero otherwise. The
full_stack launch runs this and waits for a clean exit before proceeding.

Parameters:
  threshold   float  (default 25.0)  — minimum % required
  timeout_sec float  (default 10.0)  — max time to wait for a BMS message
  topic       string (default /hdas/bms)

Exit codes:
  0  OK (battery >= threshold)
  1  battery below threshold
  2  no BMS message in timeout
  3  missing hdas_msg package (non-fatal fallback to success — with a warning)
"""
import sys

import rclpy
from rclpy.node import Node


class BatteryGate(Node):
    def __init__(self):
        super().__init__("battery_gate")
        self.declare_parameter("threshold", 25.0)
        self.declare_parameter("timeout_sec", 10.0)
        self.declare_parameter("topic", "/hdas/bms")
        self.threshold = float(self.get_parameter("threshold").value)
        self.timeout = float(self.get_parameter("timeout_sec").value)
        self.topic = str(self.get_parameter("topic").value)

        self.result = None   # exit code
        try:
            from hdas_msg.msg import Bms
        except Exception as e:
            self.get_logger().warn(
                f"hdas_msg not importable ({e}); skipping battery gate. "
                "Install/source Galaxea install/setup.bash before launching."
            )
            self.result = 3
            return

        self.sub = self.create_subscription(Bms, self.topic, self._on_bms, 10)
        self.deadline = self.create_timer(self.timeout, self._timeout)
        self.get_logger().info(
            f"Listening on {self.topic} for up to {self.timeout}s "
            f"(threshold={self.threshold:.0f}%)."
        )

    def _on_bms(self, msg):
        pct = float(getattr(msg, "capital", -1.0))
        volts = float(getattr(msg, "voltage", 0.0))
        if pct < 0:
            self.get_logger().warn("BMS msg has no 'capital' field; passing-through.")
            self.result = 0
            return
        self.get_logger().info(f"Battery: {pct:.1f}%, voltage: {volts:.2f} V")
        if pct < self.threshold:
            self.get_logger().error(
                f"ABORT: battery {pct:.1f}% < threshold {self.threshold:.0f}%. "
                "Charge or swap batteries before launching Nav2."
            )
            self.result = 1
        else:
            self.result = 0

    def _timeout(self):
        if self.result is None:
            self.get_logger().error(
                f"No BMS message received on {self.topic} within {self.timeout}s. "
                "Is the Galaxea body stack (HDAS) running?"
            )
            self.result = 2


def main():
    rclpy.init()
    n = BatteryGate()
    try:
        while rclpy.ok() and n.result is None:
            rclpy.spin_once(n, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    code = n.result if n.result is not None else 2
    n.destroy_node()
    try:
        rclpy.shutdown()
    except Exception:
        pass
    sys.exit(code)


if __name__ == "__main__":
    main()
