#!/usr/bin/env python3
"""
Merge Galaxea's per-subsystem JointState topics into a single /joint_states
topic (50 Hz), so that robot_state_publisher has everything it needs to
compute TF for the whole robot.

Galaxea publishes:
  /hdas/feedback_chassis         [steer_fl, steer_fr, steer_rear] position
                                 [v_fl,     v_fr,     v_rear    ] velocity
  /hdas/feedback_torso           4 joints
  /hdas/feedback_arm_left        7 joints
  /hdas/feedback_arm_right       7 joints
  /hdas/feedback_gripper_left    2 prismatic finger joints
  /hdas/feedback_gripper_right   2 prismatic finger joints

Galaxea's JointStates sometimes ship without names (positional). We map index
-> URDF joint name with the URDF order below (verified from mobiman URDF).

For joints with no feedback (wheel_motor_joint* since we only get velocity),
we publish position=0 which freezes wheel rotation in TF — fine for Nav2.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy


# Canonical joint name order (from r1_pro.urdf analysis, Phase 0 recon).
CHASSIS_STEER = ["steer_motor_joint1", "steer_motor_joint2", "steer_motor_joint3"]
CHASSIS_WHEEL = ["wheel_motor_joint1", "wheel_motor_joint2", "wheel_motor_joint3"]
TORSO         = ["torso_joint1", "torso_joint2", "torso_joint3", "torso_joint4"]
ARM_L         = [f"left_arm_joint{i}" for i in range(1, 8)]
ARM_R         = [f"right_arm_joint{i}" for i in range(1, 8)]
GRIPPER_L     = ["left_gripper_finger_joint1", "left_gripper_finger_joint2"]
GRIPPER_R     = ["right_gripper_finger_joint1", "right_gripper_finger_joint2"]


class JointStateBridge(Node):
    def __init__(self):
        super().__init__("joint_state_bridge")

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )

        self.state = {}  # name -> (position, velocity)
        # Pre-populate known joints with 0 so TF doesn't complain before first msg.
        for n in CHASSIS_STEER + CHASSIS_WHEEL + TORSO + ARM_L + ARM_R + GRIPPER_L + GRIPPER_R:
            self.state[n] = (0.0, 0.0)

        self.create_subscription(JointState, "/hdas/feedback_chassis", self._chassis_cb, qos)
        self.create_subscription(JointState, "/hdas/feedback_torso",   self._mk_cb(TORSO), qos)
        self.create_subscription(JointState, "/hdas/feedback_arm_left",  self._mk_cb(ARM_L), qos)
        self.create_subscription(JointState, "/hdas/feedback_arm_right", self._mk_cb(ARM_R), qos)
        self.create_subscription(JointState, "/hdas/feedback_gripper_left",  self._gripper_cb_left,  qos)
        self.create_subscription(JointState, "/hdas/feedback_gripper_right", self._gripper_cb_right, qos)

        self.pub = self.create_publisher(JointState, "/joint_states", 10)
        self.timer = self.create_timer(1.0 / 50.0, self._publish)
        self.get_logger().info("joint_state_bridge started (50 Hz).")

    def _mk_cb(self, names):
        """Closure: positional mapping of msg.position onto `names`."""
        def cb(msg: JointState):
            n = min(len(names), len(msg.position))
            vels = msg.velocity if msg.velocity else [0.0] * n
            for i in range(n):
                v = vels[i] if i < len(vels) else 0.0
                self.state[names[i]] = (msg.position[i], v)
        return cb

    def _chassis_cb(self, msg: JointState):
        # position = [steer_fl, steer_fr, steer_rear]
        # velocity = [v_fl,     v_fr,     v_rear]  (ground velocity of wheel, m/s)
        n = min(3, len(msg.position))
        for i in range(n):
            self.state[CHASSIS_STEER[i]] = (msg.position[i], 0.0)
        # We don't integrate wheel rotation; leave at 0 but use velocity field.
        nv = min(3, len(msg.velocity))
        for i in range(nv):
            # Convert ground m/s to rad/s assuming wheel radius 0.07 m.
            self.state[CHASSIS_WHEEL[i]] = (0.0, msg.velocity[i] / 0.07)

    def _gripper_cb_left(self, msg: JointState):
        if not msg.position:
            return
        # Galaxea gripper feedback is a single stroke value (0 .. 0.05 m).
        # Our URDF has two prismatic fingers, mirrored (finger2 is negative of finger1).
        p = float(msg.position[0])
        self.state[GRIPPER_L[0]] = (p, 0.0)
        self.state[GRIPPER_L[1]] = (-p, 0.0)

    def _gripper_cb_right(self, msg: JointState):
        if not msg.position:
            return
        p = float(msg.position[0])
        self.state[GRIPPER_R[0]] = (p, 0.0)
        self.state[GRIPPER_R[1]] = (-p, 0.0)

    def _publish(self):
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        names, positions, velocities = [], [], []
        for n, (p, v) in self.state.items():
            names.append(n)
            positions.append(p)
            velocities.append(v)
        js.name = names
        js.position = positions
        js.velocity = velocities
        self.pub.publish(js)


def main():
    rclpy.init()
    n = JointStateBridge()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
