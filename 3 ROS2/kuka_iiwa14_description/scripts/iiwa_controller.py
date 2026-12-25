#!/usr/bin/env python3
"""Controller node: Cartesian trajectory with inverse kinematics, over ROS 2.

Subscribes  /joint_states    sensor_msgs/JointState   measured angles
Publishes   /joint_command   sensor_msgs/JointState   commanded angles

This closes the loop. Every cycle the node takes the measured joint angles off
the topic, works out where the tool should be at this instant, solves inverse
kinematics for it, and publishes the result back. Nothing is passed in memory:
the command and the measurement both travel as DDS messages.

The kinematics comes from kuka_iiwa14.urdf -- the same file robot_state_publisher
loads -- so every angle here means exactly what RViz shows.

Paths:
    star    a pentagram, stroke order 1-3-5-2-4-1, each stroke starting and
            ending at rest because a corner is a direction reversal
    line    a straight segment, out and back
    hold    stay at the home pose

Run:
    ros2 run kuka_iiwa14_description iiwa_controller.py
    ros2 run kuka_iiwa14_description iiwa_controller.py --ros-args -p path:=line
"""
import os
import sys

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import JointState

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from iiwa_kinematics import Chain, quintic, star_points   # noqa: E402

JOINT_NAMES = [f'Joint{i}' for i in range(1, 8)]
RATE_HZ = 50.0

# A well-conditioned pose to work around: manipulability 0.076, tool well clear
# of the base. Found by sampling the workspace, see the note in the README.
HOME_DEG = [20.11, 39.14, 9.59, -50.22, -22.89, 49.55, -12.28]


class Controller(Node):

    def __init__(self) -> None:
        super().__init__('iiwa_controller')

        self.declare_parameter('path', 'star')
        self.declare_parameter('radius', 0.08)
        self.declare_parameter('stroke_time', 2.0)
        self.declare_parameter('approach_time', 3.0)
        self.declare_parameter('loop', True)
        self.declare_parameter('feedforward', True)

        self.path_name = self.get_parameter('path').value
        self.radius = float(self.get_parameter('radius').value)
        self.stroke_t = float(self.get_parameter('stroke_time').value)
        self.approach_t = float(self.get_parameter('approach_time').value)
        self.loop = bool(self.get_parameter('loop').value)
        self.feedforward = bool(self.get_parameter('feedforward').value)

        # The plant is critically damped at these bandwidths (gains.mat), so a
        # joint tracking a ramp of rate v settles with a lag of 2*v/wn. Adding
        # that term to the command cancels the lag. Same idea as the velocity
        # feedforward init_params.m applies in the MATLAB trajectory mode.
        self.wn = 2.0 * np.pi * np.array([1.5, 1.5, 2.0, 2.0, 3.0, 3.0, 3.0])
        self.q_des_prev = None

        urdf = os.path.join(
            get_package_share_directory('kuka_iiwa14_description'),
            'urdf', 'kuka_iiwa14.urdf')
        self.chain = Chain(urdf)
        self.get_logger().info(f'kinematics from {urdf} | {self.chain.n} DOF')

        self.q_home = np.deg2rad(HOME_DEG)
        T_home = self.chain.fk(self.q_home)
        self.R_hold = T_home[:3, :3].copy()
        centre = T_home[:3, 3].copy()

        if self.path_name == 'star':
            self.P = star_points(centre, self.radius)
            self.n_seg = 5
        elif self.path_name == 'line':
            a = centre + np.array([0.0, 0.0, -self.radius])
            b = centre + np.array([0.0, 0.0, self.radius])
            self.P = np.array([a, b, a])
            self.n_seg = 2
        else:
            self.P = np.array([centre, centre])
            self.n_seg = 1

        self.draw_t = self.n_seg * self.stroke_t
        self.q_ik = self.q_home.copy()      # IK seed, carried between cycles
        self.q_meas = None
        self.t = 0.0
        self.err_max = 0.0
        self.err_sum = 0.0
        self.err_n = 0
        self.reported = False

        self.pub = self.create_publisher(JointState, 'joint_command', 10)
        self.sub = self.create_subscription(
            JointState, 'joint_states', self.on_state, 10)
        self.create_timer(1.0 / RATE_HZ, self.tick)

        self.get_logger().info(
            f"path '{self.path_name}' | radius {self.radius*1e3:.0f} mm | "
            f"approach {self.approach_t:.1f} s then {self.draw_t:.1f} s of motion | "
            f"feedforward {'ON' if self.feedforward else 'OFF'}")

    # ----------------------------------------------------------------
    def on_state(self, msg: JointState) -> None:
        if not msg.position:
            return
        q = np.zeros(7)
        for name, value in zip(msg.name, msg.position):
            if name in JOINT_NAMES:
                q[JOINT_NAMES.index(name)] = value
        self.q_meas = q

    # ----------------------------------------------------------------
    def desired_point(self, t: float) -> np.ndarray:
        """Where the tool should be at time t."""
        if t < self.approach_t:
            return self.P[0]
        u = (t - self.approach_t) / self.stroke_t
        if u >= self.n_seg:
            return self.P[self.n_seg]
        seg = int(u)
        s = quintic(u - seg)
        return self.P[seg] + s * (self.P[seg + 1] - self.P[seg])

    # ----------------------------------------------------------------
    def tick(self) -> None:
        dt = 1.0 / RATE_HZ
        self.t += dt
        total = self.approach_t + self.draw_t

        if self.t > total + 1.0:
            if self.loop:
                self.t = self.approach_t          # replay the path, skip approach
                # Start the statistics again each lap. The first lap carries the
                # transient left over from the approach handover, which is not
                # what we are trying to measure.
                self.err_max = 0.0
                self.err_sum = 0.0
                self.err_n = 0
                self.q_des_prev = None
            elif not self.reported:
                self.report()
                self.reported = True
                return
            else:
                return

        p_des = self.desired_point(self.t)

        T = np.eye(4)
        T[:3, :3] = self.R_hold
        T[:3, 3] = p_des

        if self.t < self.approach_t:
            # ease from home joint angles to the first corner, in joint space
            s = quintic(self.t / self.approach_t)
            q_target, _, _, _ = self.chain.ik(T, self.q_home, iters=100)
            q_des = self.q_home + s * (q_target - self.q_home)
            self.q_ik = q_target
            self.q_des_prev = None
        else:
            q_des, converged, iters, err = self.chain.ik(
                T, self.q_ik, iters=60, tol=1e-10)
            if not converged and err > 1e-4:
                self.get_logger().warn(
                    f'IK residual {err:.2e} after {iters} iterations at t={self.t:.2f}')
            self.q_ik = q_des

            # score how well the plant is actually following, using the
            # measurement that came back over the topic
            if self.q_meas is not None:
                p_act = self.chain.fk(self.q_meas)[:3, 3]
                e = 1e3 * float(np.linalg.norm(p_act - p_des))
                self.err_max = max(self.err_max, e)
                self.err_sum += e
                self.err_n += 1

        # velocity feedforward: cancel the servo's steady-state lag
        if self.feedforward and self.q_des_prev is not None:
            q_dot = (q_des - self.q_des_prev) * RATE_HZ
            q_cmd = q_des + (2.0 / self.wn) * q_dot
        else:
            q_cmd = q_des
        self.q_des_prev = q_des.copy()

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINT_NAMES
        msg.position = [float(v) for v in q_cmd]
        msg.velocity = []
        msg.effort = []
        self.pub.publish(msg)

        if self.err_n and self.err_n % int(RATE_HZ * 2) == 0:
            self.get_logger().info(
                f'tracking: max {self.err_max:.2f} mm, mean '
                f'{self.err_sum / self.err_n:.2f} mm over {self.err_n} samples')

    # ----------------------------------------------------------------
    def report(self) -> None:
        if not self.err_n:
            self.get_logger().info('no measurements received -- is the plant running?')
            return
        self.get_logger().info(
            '=== path finished ===  feedforward %s | max %.3f mm, mean %.3f mm, %d samples'
            % ('ON' if self.feedforward else 'OFF',
               self.err_max, self.err_sum / self.err_n, self.err_n))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Controller()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.report()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
