#!/usr/bin/env python3
"""Plant node: the robot as seven closed joint servos.

Subscribes  /joint_command   sensor_msgs/JointState   desired joint angles
Publishes   /joint_states    sensor_msgs/JointState   measured angles + rates

Each joint is integrated as the second-order system that the project's own gain
design produces. With Kp = J*wn^2 and Kd = 2*J*wn the closed-loop error obeys

    e_ddot + 2*zeta*wn*e_dot + wn^2 * e = 0

so the plant needs only wn and zeta, not the inertias -- they cancel. The
bandwidths below are the ones in gains.mat: 1.5, 1.5, 2, 2, 3, 3, 3 Hz, with
zeta = 1 (critical damping) exactly as tune_gains.m computed them.

What this is NOT: the coupled Simscape multibody model. There is no mass-matrix
cross-coupling, no Coriolis term and no gravity here -- each joint is
independent. It reproduces the designed per-joint response, which is what the
ROS 2 loop needs in order to be exercised honestly, and nothing more.
"""
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

JOINT_NAMES = [f'Joint{i}' for i in range(1, 8)]

# design bandwidths from gains.mat: 3pi 3pi 4pi 4pi 6pi 6pi 6pi rad/s
WN = 2.0 * np.pi * np.array([1.5, 1.5, 2.0, 2.0, 3.0, 3.0, 3.0])
ZETA = 1.0                       # critical damping, as designed
RATE_HZ = 200.0                  # integration rate
PUBLISH_HZ = 50.0                # joint_states rate

# generous joint-rate ceiling, from the URDF's velocity limit
QD_MAX = 2.0


class Plant(Node):

    def __init__(self) -> None:
        super().__init__('iiwa_plant')

        self.declare_parameter('initial_position', [0.0] * 7)
        q0 = np.array(self.get_parameter('initial_position').value, dtype=float)
        if q0.size != 7:
            q0 = np.zeros(7)

        self.q = q0.copy()
        self.qd = np.zeros(7)
        self.q_cmd = q0.copy()
        self.have_cmd = False

        self.dt = 1.0 / RATE_HZ
        self.pub = self.create_publisher(JointState, 'joint_states', 10)
        self.sub = self.create_subscription(
            JointState, 'joint_command', self.on_command, 10)

        self.create_timer(self.dt, self.step)
        self.create_timer(1.0 / PUBLISH_HZ, self.publish)

        self.get_logger().info(
            'plant up | bandwidths Hz: ' + np.array2string(WN / (2 * np.pi), precision=1) +
            f' | zeta={ZETA:g} | integrating at {RATE_HZ:.0f} Hz')

    # ----------------------------------------------------------------
    def on_command(self, msg: JointState) -> None:
        """Accept a command, matching by joint name so order cannot bite us."""
        if not msg.position:
            return
        cmd = self.q_cmd.copy()
        for name, value in zip(msg.name, msg.position):
            if name in JOINT_NAMES:
                cmd[JOINT_NAMES.index(name)] = value
        self.q_cmd = cmd
        if not self.have_cmd:
            self.have_cmd = True
            self.get_logger().info('first command received, tracking')

    # ----------------------------------------------------------------
    def step(self) -> None:
        """One integration step of the designed closed-loop dynamics."""
        e = self.q_cmd - self.q
        qdd = WN ** 2 * e - 2.0 * ZETA * WN * self.qd
        self.qd = np.clip(self.qd + qdd * self.dt, -QD_MAX, QD_MAX)
        self.q = self.q + self.qd * self.dt

    # ----------------------------------------------------------------
    def publish(self) -> None:
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINT_NAMES
        msg.position = [float(v) for v in self.q]
        msg.velocity = [float(v) for v in self.qd]
        msg.effort = []
        self.pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Plant()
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
