#!/usr/bin/env python3
"""Torque controller node: every motion-control law of the course slides.

Subscribes  /joint_states          sensor_msgs/JointState   measured q, qd
Publishes   /joint_effort_command  sensor_msgs/JointState   joint torques (effort)
            /tool_path             visualization_msgs/MarkerArray   for RViz: the desired
                                   path (grey) and the path the tool really draws (orange)

Runs against iiwa_mujoco_plant.py in torque mode (torque_loop.launch.py).
The plant ticks every 2 ms of simulation time and publishes the state; this
node answers each state message at once with a torque, so the loop runs at
500 Hz with one message hop of delay, on simulation time (/clock).

The node knows only the URDF: the kinematics, M(q), C(q,qd) qd, g(q), the
Jacobian and Jdot qd all come from kuka_iiwa14.urdf (iiwa_dynamics.py). The
plant is the CAD model, so every law works with a real, small model error.

    law:=ijc       decentralized PID per joint on the IK reference
    law:=rmrc      decentralized, resolved motion rate  dq = J# (x_d - x)
    law:=pd        joint PD                      (slide 12)
    law:=pd_g      joint PD + gravity            (slide 17)
    law:=id_pd     joint inverse dynamics, PD    (slides 19-21)
    law:=id_pid    joint inverse dynamics, PID
    law:=op_pd_g   operational PD + gravity, joint damping   (slide 27)
    law:=op_pd_gx  operational PD + gravity, task damping    (slide 28)
    law:=op_id     operational inverse dynamics              (slides 29-30)

    path:=star | line | hold

The node logs the tool-position error on every lap of the path and, for
path:=hold, the joint error against the slide-16 prediction for PD control,
    q - q_d = -Kp^-1 g(q).
"""
import os
import sys

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from iiwa_dynamics import Model                                   # noqa: E402
from iiwa_control_laws import (LAWS, DESCRIPTION, KP_J, Reference,  # noqa: E402
                               TorqueController)

JOINT_NAMES = [f'Joint{i}' for i in range(1, 8)]
HOME_DEG = [20.11, 39.14, 9.59, -50.22, -22.89, 49.55, -12.28]


class TorqueNode(Node):

    def __init__(self) -> None:
        super().__init__('iiwa_torque_controller')
        self.declare_parameter('law', 'op_id')
        self.declare_parameter('path', 'star')
        self.declare_parameter('radius', 0.08)
        self.declare_parameter('stroke_time', 2.0)
        self.declare_parameter('approach_time', 3.0)
        self.declare_parameter('record', '')
        self.declare_parameter('initial_position', [float(np.deg2rad(a)) for a in HOME_DEG])

        law = str(self.get_parameter('law').value)
        if law not in LAWS:
            self.get_logger().error(f"unknown law '{law}'. Choose one of: {', '.join(LAWS)}")
            raise SystemExit(2)
        self.law = law
        self.path = str(self.get_parameter('path').value)
        q_home = np.array(self.get_parameter('initial_position').value, float)

        urdf = os.path.join(get_package_share_directory('kuka_iiwa14_description'),
                            'urdf', 'kuka_iiwa14.urdf')
        self.model = Model(urdf)
        self.declare_parameter('weld_tip', False)
        if self.get_parameter('weld_tip').value:
            # Outermost vertex along Welder.stl +Y, in mm. Body8 visual
            # uses scale 0.001 and Rx(pi/2), hence (x, -z, y) in metres.
            # Append after inertia aggregation: this frame has no mass or DOF.
            from iiwa_kinematics import Joint
            tip = [-0.0141413279, 0.0000000000, 0.1228529739]
            self.model.chain.joints.append(Joint('weld_tip', 'fixed', tip,
                                                 [0, 0, 0], [0, 0, 1], None))
            self.get_logger().info(f'Welding tip relative to Body8 (m): {tip}')
        self.get_logger().info(f'model from {urdf}: {self.model.mass_.sum():.2f} kg moving, '
                               f'{self.model.n} joints. Building the reference ...')
        # A vertical arm is singular and a star above it is out of reach.
        # Use joint space until the original first star vertex is reached.
        centre = np.deg2rad(HOME_DEG) if self.path == 'star' and not q_home.any() else q_home
        self.ref = Reference(self.model, centre, path=self.path, q_initial=q_home,
                             radius=float(self.get_parameter('radius').value),
                             stroke_time=float(self.get_parameter('stroke_time').value),
                             approach_time=float(self.get_parameter('approach_time').value))
        self.ctrl = TorqueController(law, self.model, self.ref, q_home)

        self.t0 = None
        self.lap = -1
        self.err = []
        self.tau_peak = np.zeros(7)
        self.n_msgs = 0
        self.last_q = None
        self.next_hold_report = 2.0
        self.record = str(self.get_parameter('record').value)
        self.rec = []

        self.pub = self.create_publisher(JointState, 'joint_effort_command', 10)
        self.viz = self.create_publisher(MarkerArray, 'tool_path', 1)
        self.trail = []
        self.trail_lap = -1
        n_draw = int(round(self.ref.draw_t / self.ref.dt)) if self.ref.draw_t else 1
        self.desired_pts = self.ref.p[self.ref.na:self.ref.na + n_draw + 1:20]
        self.sub = self.create_subscription(JointState, 'joint_states', self.on_state, 10)
        self.get_logger().info(
            f"law '{law}': {DESCRIPTION[law]} | path '{self.path}' | "
            f"approach {self.ref.approach_t:.1f} s, then laps of {self.ref.lap:.1f} s")

    # ------------------------------------------------------------------
    def on_state(self, msg: JointState) -> None:
        if len(msg.position) < 7 or len(msg.velocity) < 7:
            return
        q = np.zeros(7)
        w = np.zeros(7)
        for name, p, v in zip(msg.name, msg.position, msg.velocity):
            if name in JOINT_NAMES:
                i = JOINT_NAMES.index(name)
                q[i], w[i] = p, v
        stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        if self.t0 is None:
            self.t0 = stamp
            self.get_logger().info(f'First measured angles (deg): {np.round(np.rad2deg(q), 3).tolist()}')
        t = stamp - self.t0

        tau = self.ctrl.compute(t, q, w)

        out = JointState()
        out.header.stamp = msg.header.stamp
        out.name = JOINT_NAMES
        out.effort = [float(v) for v in tau]
        self.pub.publish(out)

        self.n_msgs += 1
        if self.n_msgs % 10 == 0:
            self.update_trail(t, q, msg.header.stamp)
        if self.record:
            self.rec.append(np.concatenate([[t, self.get_clock().now().nanoseconds * 1e-9], q, w, tau]))
        self.last_q = q
        self.score(t, q, tau)

    # ------------------------------------------------------------------
    def update_trail(self, t, q, stamp) -> None:
        """Every 20 ms: add the tool point to the trail; every 60 ms: publish both lines."""
        ref = self.ref
        if self.path != 'hold' and t >= ref.approach_t:
            lap = int((t - ref.approach_t) // ref.lap)
            if lap != self.trail_lap:              # a new lap starts with a fresh trail
                self.trail, self.trail_lap = [], lap
            if ref.drawing(t):
                self.trail.append(self.model.tool(q)[:3, 3].copy())
        if self.n_msgs % 30:
            return
        out = MarkerArray()
        for mid, pts, rgba, width in ((0, self.desired_pts, (0.75, 0.75, 0.75, 0.6), 0.002),
                                      (1, self.trail, (1.0, 0.42, 0.11, 1.0), 0.004)):
            mk = Marker()
            mk.header.frame_id = 'Base'
            mk.header.stamp = stamp
            mk.ns, mk.id = 'tool_path', mid
            mk.type, mk.action = Marker.LINE_STRIP, Marker.ADD
            mk.pose.orientation.w = 1.0
            mk.scale.x = width
            mk.color.r, mk.color.g, mk.color.b, mk.color.a = rgba
            mk.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in pts]
            if len(mk.points) < 2:
                mk.action = Marker.DELETE
            out.markers.append(mk)
        self.viz.publish(out)

    def score(self, t, q, tau) -> None:
        ref = self.ref
        if self.path == 'hold':
            if t >= self.next_hold_report:
                self.next_hold_report += 2.0
                e = np.rad2deg(q - ref.q_home)
                msg = 'hold: q - q_d [deg] = ' + ' '.join(f'{v:+.3f}' for v in e)
                if self.law == 'pd':
                    pred = np.rad2deg(-self.model.gravity(q) / KP_J)
                    msg += ' | slide 16, -Kp^-1 g(q) = ' + ' '.join(f'{v:+.3f}' for v in pred)
                sag = 1e3 * np.linalg.norm(self.model.tool(q)[:3, 3] - ref.p[0])
                self.get_logger().info(msg + f' | tool off by {sag:.2f} mm')
            return
        if t < ref.approach_t:
            return
        lap = int((t - ref.approach_t) // ref.lap)
        if lap != self.lap:
            self.finish_lap()
            self.lap = lap
        if ref.drawing(t):
            k = ref.index(t)
            p = self.model.tool(q)[:3, 3]
            self.err.append(1e3 * float(np.linalg.norm(p - ref.p[k])))
            self.tau_peak = np.maximum(self.tau_peak, np.abs(tau))

    def finish_lap(self) -> None:
        if not self.err:
            return
        e = np.array(self.err)
        self.get_logger().info(
            f'lap {self.lap + 1} [{self.law}]  tracking: max {e.max():.2f} mm, mean {e.mean():.2f} mm '
            f'over {e.size} samples | peak |tau| ' + ' '.join(f'{v:.0f}' for v in self.tau_peak) + ' N m')
        self.err = []
        self.tau_peak = np.zeros(7)
        if self.record and self.rec:
            np.save(self.record, np.array(self.rec))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TorqueNode()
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
