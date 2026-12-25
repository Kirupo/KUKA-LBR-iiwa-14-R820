#!/usr/bin/env python3
"""Publish a smooth joint sweep on /joint_states so the arm moves in RViz.

A ROS 2 node that drives the seven revolute joints of kuka_iiwa14 through a
quintic ease-in/ease-out sweep and back, for ever, at 50 Hz.

The quintic blend 10u^3 - 15u^4 + 6u^5 is the same profile used by the group's
MATLAB trajectory scripts: zero velocity and zero acceleration at both ends.

    ros2 run kuka_iiwa14_description joint_sweep.py
"""
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

JOINT_NAMES = [f'Joint{i}' for i in range(1, 8)]

# target angles in degrees, matching the step used in the MATLAB demo
TARGET_DEG = [30.0, -20.0, 30.0, -30.0, 40.0, -30.0, 45.0]

RATE_HZ = 50.0
SWEEP_S = 4.0          # seconds out, then the same back


def quintic(u: float) -> float:
    """Ease 0 -> 1 with zero velocity and acceleration at both ends."""
    u = min(max(u, 0.0), 1.0)
    return 10.0 * u ** 3 - 15.0 * u ** 4 + 6.0 * u ** 5


class JointSweep(Node):

    def __init__(self) -> None:
        super().__init__('joint_sweep')
        self.pub = self.create_publisher(JointState, 'joint_states', 10)
        self.target = [math.radians(d) for d in TARGET_DEG]
        self.t = 0.0
        self.dt = 1.0 / RATE_HZ
        self.timer = self.create_timer(self.dt, self.tick)
        self.get_logger().info(
            f'publishing /joint_states at {RATE_HZ:.0f} Hz, '
            f'{SWEEP_S:.1f} s each way'
        )

    def tick(self) -> None:
        # triangle wave in [0,1]: out over SWEEP_S, back over SWEEP_S
        phase = (self.t % (2.0 * SWEEP_S)) / SWEEP_S
        u = phase if phase <= 1.0 else 2.0 - phase
        s = quintic(u)

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINT_NAMES
        msg.position = [s * q for q in self.target]
        msg.velocity = []
        msg.effort = []
        self.pub.publish(msg)

        self.t += self.dt


def main(args=None) -> None:
    rclpy.init(args=args)
    node = JointSweep()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
