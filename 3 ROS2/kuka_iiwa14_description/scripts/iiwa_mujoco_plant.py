#!/usr/bin/env python3
"""Plant node: the robot as the full coupled multibody model, in MuJoCo.

A drop-in alternative to iiwa_plant.py, with the same interface:
Subscribes  /joint_command   sensor_msgs/JointState   desired joint angles
Publishes   /joint_states    sensor_msgs/JointState   measured angles, rates
                                                      and applied joint torques

Where iiwa_plant.py integrates seven independent second-order joints, this node
integrates the real arm: the mass matrix with its coupling, the Coriolis and
centrifugal terms and gravity, from the MuJoCo model built straight out of the
CAD export (mujoco/iiwa_cad.xml, verified against the Simscape model to 1e-8).
Inside, a joint servo turns the commanded angles into torques, the way the
robot's own cabinet would:

    servo:=ctc_i   computed torque with an integral term (default)
                   tau = M(q)(-3wc qd + 3wc^2 e + wc^3 int e) + C(q,qd)qd + g(q)
    servo:=ijc     the project's independent joint PID, integrator preloaded
                   with gravity, gains from gains.mat
    servo:=torque  no servo at all: the node applies the joint torques it
                   receives on /joint_effort_command (sensor_msgs/JointState,
                   effort field) and a torque controller node closes the loop
                   (iiwa_torque_controller.py, torque_loop.launch.py). In this
                   mode the node runs a 2 ms tick, publishes /joint_states every
                   tick and drives the ROS clock (/clock, simulation time), so
                   the whole loop runs on simulation time. LOCK-STEP: the plant
                   advances only once the torque answering its latest state has
                   arrived (the controller echoes the state's stamp), so the
                   torque computed from the state at step k acts over step k,
                   exactly like a sampled controller with zero-order hold, on any
                   computer, however busy. If no answer comes within 0.25 s the
                   plant stops waiting and runs on its own. Until the
                   first torque arrives, and whenever torques stop arriving for
                   50 ms, the plant holds the arm itself (PD + gravity on the
                   last held pose), like the brake/hold of a real cabinet.

JOINT CONVENTION. The URDF, and therefore every ROS topic, uses the D-H joint
senses. In the CAD model joints A3..A7 turn the other way. This node converts
at the boundary:  q_cad = S q_urdf,  S = diag(1, 1, -1, -1, -1, -1, -1).

Requires:  pip install mujoco      (inside Ubuntu / WSL)
"""
import os
import time
import numpy as np

try:
    import mujoco
except ImportError as exc:                      # pragma: no cover
    raise SystemExit('iiwa_mujoco_plant: MuJoCo is not installed. Run  pip install mujoco') from exc

JOINT_NAMES = [f'Joint{i}' for i in range(1, 8)]
S = np.array([1, 1, -1, -1, -1, -1, -1.0])
TAU_MAX = np.array([320, 320, 176, 176, 110, 40, 40.0])

# project gains (gains.mat): Kp = wn^2 J, Kd = 2 wn J, Ki = 0.2 wn Kp
KP = np.array([300.16, 341.33, 109.39, 107.47, 7.6532, 7.1204, 0.16165])
KD = np.array([63.695, 72.432, 17.410, 17.105, 0.81203, 0.75550, 0.017151])
KI = np.array([565.78, 643.39, 274.93, 270.11, 28.852, 26.843, 0.60940])
WC = 2.0 * np.pi * 2.5                          # computed-torque outer loop, 2.5 Hz

RATE_HZ = 200.0                                 # timer rate (position servos)
TORQUE_RATE_HZ = 500.0                          # timer rate, torque mode
WATCHDOG = 0.05                                 # s of simulation time without a torque -> hold
LOCKSTEP_WAIT = 0.25                            # s of wall time to wait for a reply before free-running
SUBSTEP = 2e-4                                  # physics step (s): 25 per timer tick
PUBLISH_HZ = 50.0
HOME_DEG = [20.11, 39.14, 9.59, -50.22, -22.89, 49.55, -12.28]


class MujocoArm:
    """The physics and the servo, free of ROS so it can be tested on its own."""

    def __init__(self, xml_path, q0_urdf, servo='ctc_i'):
        self.m = mujoco.MjModel.from_xml_path(xml_path)
        self.m.opt.timestep = SUBSTEP
        self.m.opt.integrator = mujoco.mjtIntegrator.mjINT_RK4
        self.d = mujoco.MjData(self.m)
        self.k = mujoco.MjData(self.m)          # scratch data for the model terms
        self.servo = servo
        q0 = S * np.asarray(q0_urdf, float)
        self.d.qpos[:7] = q0
        mujoco.mj_forward(self.m, self.d)
        self.cmd = q0.copy()
        self.xI = self._terms(q0, np.zeros(7))[1]   # gravity preload (IJC)
        self.xC = np.zeros(7)
        self.tau = np.zeros(7)
        self.tau_cmd = None                     # torque mode: last received torque (CAD senses)
        self.t = 0.0                            # simulation time (s)
        self.t_cmd = -1.0
        self.q_hold = q0.copy()

    def _terms(self, q, w):
        self.k.qpos[:7] = q
        self.k.qvel[:7] = w
        mujoco.mj_forward(self.m, self.k)
        M = np.zeros((self.m.nv, self.m.nv))
        mujoco.mj_fullM(self.m, self.k, M)
        return M[:7, :7], self.k.qfrc_bias[:7].copy()

    def set_command(self, q_urdf):
        self.cmd = S * np.asarray(q_urdf, float)

    def set_torque(self, tau_urdf):
        """Torque mode. tau_cad = S tau_urdf (the power tau.qd is the same)."""
        self.tau_cmd = S * np.asarray(tau_urdf, float)
        self.t_cmd = self.t

    def holding(self):
        return self.tau_cmd is None or self.t - self.t_cmd > WATCHDOG

    def advance(self, T):
        for _ in range(int(round(T / SUBSTEP))):
            q, w = self.d.qpos[:7].copy(), self.d.qvel[:7].copy()
            e = self.cmd - q
            if self.servo == 'torque':
                if self.holding():
                    h = self._terms(q, np.zeros(7))[1]
                    tau = h + KP * (self.q_hold - q) - KD * w
                else:
                    tau = self.tau_cmd
                    self.q_hold = q.copy()
            elif self.servo == 'ijc':
                tau = KP * e - KD * w + self.xI
                self.xI = np.clip(self.xI + KI * e * SUBSTEP, -TAU_MAX, TAU_MAX)
            else:
                M, h = self._terms(q, w)
                tau = M @ (-3 * WC * w + 3 * WC ** 2 * e + WC ** 3 * self.xC) + h
                self.xC += e * SUBSTEP
            self.tau = np.clip(tau, -TAU_MAX, TAU_MAX)
            self.d.ctrl[:7] = self.tau
            mujoco.mj_step(self.m, self.d)
            self.t += SUBSTEP

    def state(self):
        """Angles, rates and torques, in the URDF (ROS) convention."""
        return S * self.d.qpos[:7], S * self.d.qvel[:7], S * self.tau


try:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from rosgraph_msgs.msg import Clock
    from rclpy.parameter import Parameter
    from builtin_interfaces.msg import Time
    from ament_index_python.packages import get_package_share_directory
except ImportError:                              # allows MujocoArm to be imported off-ROS
    Node = object


class MujocoPlant(Node):

    def __init__(self) -> None:
        super().__init__('iiwa_plant')
        self.declare_parameter('initial_position', [float(np.deg2rad(a)) for a in HOME_DEG])
        self.declare_parameter('servo', 'ctc_i')
        q0 = np.array(self.get_parameter('initial_position').value, dtype=float)
        if q0.size != 7:
            q0 = np.deg2rad(HOME_DEG)
        servo = str(self.get_parameter('servo').value)
        if servo not in ('ctc_i', 'ijc', 'torque'):
            self.get_logger().warn(f"unknown servo '{servo}', using ctc_i")
            servo = 'ctc_i'
        xml = os.path.join(get_package_share_directory('kuka_iiwa14_description'), 'mujoco', 'iiwa_cad.xml')
        self.arm = MujocoArm(xml, q0, servo)
        # In the upright comparison, pause simulated time on a slow PC.
        # A delayed callback must not skip any of the star reference.
        self.sync_demo = servo == 'torque' and not q0.any()
        self.have_cmd = False
        self.torque = servo == 'torque'
        self.pub = self.create_publisher(JointState, 'joint_states', 10)
        self.sub = self.create_subscription(JointState, 'joint_command', self.on_command, 10)
        if self.torque:
            # this node IS the clock: every tick advances simulation time 2 ms
            self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, False)])
            self.clock_pub = self.create_publisher(Clock, 'clock', 10)
            self.sub_tau = self.create_subscription(JointState, 'joint_effort_command', self.on_torque, 10)
            self.create_timer(0.5e-3, self.step_torque)      # polls; steps are paced by the clock
            self.was_holding = True
            self.reply_ns = -1
            self.pub_ns = -2
            self.t_pub_wall = time.monotonic()
            self.free_run = False
            self.wall0 = time.monotonic()
            self.sim0 = 0.0
            self.get_logger().info(
                f'MuJoCo plant up | coupled CAD dynamics from {xml} | servo torque | '
                f'{1e3 / TORQUE_RATE_HZ:.0f} ms tick, state and /clock every tick, '
                f'waiting for /joint_effort_command (holding the arm until then)')
            return
        self.create_timer(1.0 / RATE_HZ, self.step)
        self.create_timer(1.0 / PUBLISH_HZ, self.publish)
        self.get_logger().info(
            f'MuJoCo plant up | coupled CAD dynamics from {xml} | servo {servo} | '
            f'{int(round(1.0 / RATE_HZ / SUBSTEP))} physics steps of {SUBSTEP * 1e3:.1f} ms per tick')

    def on_torque(self, msg) -> None:
        if len(msg.effort) < 7:
            return
        tau = np.zeros(7)
        for name, value in zip(msg.name, msg.effort):
            if name in JOINT_NAMES:
                tau[JOINT_NAMES.index(name)] = value
        stamp_ns = msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec
        if self.sync_demo and stamp_ns != self.pub_ns:
            return
        self.arm.set_torque(tau)
        self.reply_ns = stamp_ns
        if not self.have_cmd:
            self.have_cmd = True
            self.was_holding = False
            self.get_logger().info('first torque command received, torque control active (lock-step)')
        if self.free_run and self.reply_ns == self.pub_ns:
            self.free_run = False
        if self.reply_ns == self.pub_ns:
            self.step_torque()                            # answer in: step now if it is due

    def step_torque(self) -> None:
        if self.have_cmd and not self.free_run and self.reply_ns != self.pub_ns:
            if self.sync_demo or time.monotonic() - self.t_pub_wall < LOCKSTEP_WAIT:
                return                                    # wait for the answer to the last state
            self.free_run = True
            self.get_logger().warn('no torque for the last state within 0.25 s -- running on, '
                                   'holding the arm until the controller answers again')
        # real-time pacing: never run ahead of the wall clock; if behind by
        # more than 0.1 s (a busy computer), drop the deficit and carry on
        lag = (time.monotonic() - self.wall0) - (self.arm.t - self.sim0)
        if lag < 0.0:
            return
        if lag > 0.1:
            self.wall0 += lag
        if self.sync_demo and not self.have_cmd:
            # Re-publish the stationary zero state for discovery until the
            # first reply. Only then advance the ROS simulation clock.
            if self.pub_ns >= 0 and time.monotonic() - self.t_pub_wall < 0.1:
                return
        else:
            self.arm.advance(1.0 / TORQUE_RATE_HZ)
        holding = self.arm.holding()
        if holding != self.was_holding and self.have_cmd:
            self.get_logger().warn('torque commands stopped -- plant holding the arm' if holding
                                   else 'torque commands resumed')
        self.was_holding = holding
        ns = int(round(self.arm.t * 1e9))                  # integer nanoseconds: never steps back
        if self.sync_demo:
            ns += 1000000000  # nonzero initial stamp for RViz/TF while upright
        stamp = Time(sec=ns // 1000000000, nanosec=ns % 1000000000)
        self.clock_pub.publish(Clock(clock=stamp))
        self.publish(stamp)
        self.pub_ns = ns
        self.t_pub_wall = time.monotonic()

    def on_command(self, msg) -> None:
        if not msg.position:
            return
        cmd = S * self.arm.cmd                        # current command, URDF convention
        for name, value in zip(msg.name, msg.position):
            if name in JOINT_NAMES:
                cmd[JOINT_NAMES.index(name)] = value
        self.arm.set_command(cmd)
        if not self.have_cmd:
            self.have_cmd = True
            self.get_logger().info('first command received, tracking')

    def step(self) -> None:
        self.arm.advance(1.0 / RATE_HZ)

    def publish(self, stamp=None) -> None:
        q, w, tau = self.arm.state()
        msg = JointState()
        msg.header.stamp = stamp if stamp is not None else self.get_clock().now().to_msg()
        msg.name = JOINT_NAMES
        msg.position = [float(v) for v in q]
        msg.velocity = [float(v) for v in w]
        msg.effort = [float(v) for v in tau]
        self.pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MujocoPlant()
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
