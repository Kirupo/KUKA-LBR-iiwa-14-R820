#!/usr/bin/env python3
"""The motion-control laws of the course slides (Control.pdf, Prof. O. Ramos),
for the iiwa 14, as plain Python with no ROS imports.

Every law returns a joint torque u (URDF / D-H joint senses). The robot model
the laws use (M, C qd, g, J, Jdot qd) is iiwa_dynamics.Model, built from the URDF
only. Error e = desired - measured throughout, as on the slides.

DECENTRALIZED (slides 6-7: each joint its own SISO loop, coupling = disturbance)
  ijc        per-joint PID on the IK joint reference, integrator preloaded with
             the hold torque. The project's independent-joint controller.
  rmrc       resolved-motion-rate control: dq = J# (x_d - x) from forward
             kinematics of the measured q, fed to the same per-joint PID.

CENTRALIZED, JOINT SPACE (slides 10-21)
  pd         u = Kp e + Kd (qd_d - qd)                          slide 12
             no gravity term: settles at q = q_d + Kp^-1 g(q)  slide 16
  pd_g       u = g(q) + Kp e + Kd (qd_d - qd)                   slide 17
  id_pd      u = M(q) (qdd_d + Kd e_dot + Kp e) + C qd + g      slides 19-21
  id_pid     u = M(q) (qdd_d + Kd e_dot + Kp e + Ki int e) + C qd + g

CENTRALIZED, OPERATIONAL SPACE (slides 25-30)
  op_pd_g    u = g(q) + J^T Kp (x_d - x) - Kd qd                slide 27
  op_pd_gx   u = g(q) + J^T (Kp (x_d - x) + Kd (xd_d - xd))     slide 28
  op_id      u = M(q) J# (xdd_d - Jdot qd + Kd e_dot + Kp e) + C qd + g
                                                                slides 29-30
x is the 6-D tool pose: position, and orientation as the angle-axis error
(the geometric Jacobian then applies; for the position rows it IS the analytic
Jacobian J_A). The arm has 7 joints for a 6-D task, so J is 6x7: J^-1 on the
slides becomes the pseudo-inverse J#, and the one spare degree of freedom
(the elbow) gets a posture term in the null space, the "redundancy control
using inverse dynamics and projections on the nullspace" of slide 26.
For tracking, the regulation laws of slides 27-28 carry the desired velocity
in their damping term; with xd_d = 0 they are exactly the slide laws.
"""
from __future__ import annotations

import numpy as np

from iiwa_dynamics import Model, orientation_error
from iiwa_kinematics import quintic, star_points

LAWS = ('ijc', 'rmrc', 'pd', 'pd_g', 'id_pd', 'id_pid', 'op_pd_g', 'op_pd_gx', 'op_id')
DESCRIPTION = {
    'ijc':      'decentralized PID per joint on the IK reference',
    'rmrc':     'decentralized, resolved motion rate dq = J#(x_d - x)',
    'pd':       'joint PD, no gravity compensation',
    'pd_g':     'joint PD + gravity compensation',
    'id_pd':    'joint inverse dynamics, PD + feedforward',
    'id_pid':   'joint inverse dynamics, PID + feedforward',
    'op_pd_g':  'operational-space PD + gravity, joint damping',
    'op_pd_gx': 'operational-space PD + gravity, task-space damping',
    'op_id':    'operational-space inverse dynamics',
}

# torque limits of the iiwa 14 (N m)
TAU_MAX = np.array([320, 320, 176, 176, 110, 40, 40.0])

# Joint gains of the project (gains.mat): Kp = wn^2 J, Kd = 2 wn J, Ki = 0.2 wn Kp,
# wn = 2 pi [1.5 1.5 2 2 3 3 3] rad/s. Used by ijc, rmrc, pd and pd_g.
KP_J = np.array([300.16, 341.33, 109.39, 107.47, 7.6532, 7.1204, 0.16165])
KD_J = np.array([63.695, 72.432, 17.410, 17.105, 0.81203, 0.75550, 0.017151])
KI_J = np.array([565.78, 643.39, 274.93, 270.11, 28.852, 26.843, 0.60940])

WC = 2.0 * np.pi * 2.5                         # inverse-dynamics outer-loop bandwidth (rad/s)

# operational-space PD + gravity: Kp = wx^2 Lambda0, Kd = 2 wx Lambda0, with
# Lambda0 = (J M^-1 J^T)^-1 the task-space inertia at the home pose. Constant,
# symmetric, positive definite, as slide 27 asks, and every task direction gets
# the same bandwidth wx. (A diagonal 6x6 gain cannot do that here: about the
# tool axis the arm's task inertia is only 5e-4 kg m^2, 20 000 times smaller
# than along the path, and a diagonal gain stiff enough for the position makes
# that direction ring at the sample rate.)
WX = 2.0 * np.pi * 2.0

# null-space posture (elbow) for the 7-th degree of freedom
KN = 20.0                                      # rad/s^2 per rad   (op_id)
DN = 2.0 * np.sqrt(KN)
KN_TAU = 0.3 * KP_J                            # N m per rad        (torque-level laws)


def pinv(J, lam=1e-3):
    """Damped right pseudo-inverse J^T (J J^T + lam^2 I)^-1."""
    return J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(J.shape[0]), np.eye(J.shape[0]))


# ==========================================================================
class Reference:
    """Desired motion, precomputed once: joint and Cartesian, with derivatives.

    The Cartesian path is the project's star (or a line, or hold) at constant
    tool orientation, quintic in time on every stroke. The joint reference is
    obtained by closed-loop inverse kinematics on a fine grid,
        qd = J# (xd_d + K (x_d - x(q))) + (I - J# J) k0 (q_home - q),
    and differentiated numerically, so q_d, qd_d and qdd_d are consistent with
    one another. An approach segment first eases the arm from home to the
    start of the path in joint space.
    """

    def __init__(self, model: Model, q_home, path='star', radius=0.08,
                 stroke_time=2.0, approach_time=3.0, dt=1e-3, hold_time=1.0, q_initial=None):
        self.model = model
        self.dt = dt
        q_home = np.asarray(q_home, float)
        self.q_home = q_home
        # Keep the path centre, IK seed and null-space posture independent of startup.
        q_initial = q_home if q_initial is None else np.asarray(q_initial, float)
        T0 = model.tool(q_home)
        self.R_hold = T0[:3, :3].copy()
        c = T0[:3, 3].copy()
        if path == 'star':
            P = star_points(c, radius)
        elif path == 'line':
            P = np.array([c + [0, 0, -radius], c + [0, 0, radius], c + [0, 0, -radius]])
        else:
            P = np.array([c, c])
        self.P = P
        self.n_seg = len(P) - 1
        self.approach_t = approach_time if path in ('star', 'line') else 0.0
        self.draw_t = self.n_seg * stroke_time if path in ('star', 'line') else 0.0
        self.stroke_t = stroke_time
        self.hold_t = hold_time
        self.lap = self.draw_t + hold_time           # replay period after the first pass

        # --- Cartesian path, draw phase ----------------------------------------
        def cart(t):
            if self.draw_t == 0.0:
                return P[0], np.zeros(3), np.zeros(3)
            u = t / stroke_time
            if u >= self.n_seg:
                return P[-1], np.zeros(3), np.zeros(3)
            k = int(u)
            s = u - k
            d = P[k + 1] - P[k]
            sp = 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5
            sv = (30 * s ** 2 - 60 * s ** 3 + 30 * s ** 4) / stroke_time
            sa = (60 * s - 180 * s ** 2 + 120 * s ** 3) / stroke_time ** 2
            return P[k] + sp * d, sv * d, sa * d

        # --- joint start pose: inverse kinematics of the first point -----------
        Tg = np.eye(4)
        Tg[:3, :3] = self.R_hold
        Tg[:3, 3] = P[0]
        q_start, _, _, _ = model.chain.ik(Tg, q_home, iters=200)

        # --- approach: joint-space quintic from home to q_start -----------------
        na = int(round(self.approach_t / dt))
        nd = int(round((self.draw_t + hold_time) / dt))
        N = na + nd + 1
        self.t = np.arange(N) * dt
        q = np.zeros((N, 7))
        for i in range(na):
            q[i] = q_initial + quintic(i / na) * (q_start - q_initial)
        # --- draw: CLIK on the grid ---------------------------------------------
        qi = q_start.copy()
        K = 200.0
        for i in range(na, N):
            td = (i - na) * dt
            p, v, _ = cart(td)
            fr = model._bodies(qi)                    # one pass of forward kinematics per step
            Ti = fr[2]
            e = np.concatenate([p - Ti[:3, 3], orientation_error(self.R_hold, Ti[:3, :3])])
            J = model.jacobian(qi, fr)
            Jp = pinv(J, 1e-4)
            qdot = Jp @ (np.concatenate([v, np.zeros(3)]) + K * e) \
                + (np.eye(7) - Jp @ J) @ (2.0 * (q_home - qi))
            q[i] = qi
            qi = qi + dt * qdot
        # derivatives by central differences
        qd = np.gradient(q, dt, axis=0)
        qdd = np.gradient(qd, dt, axis=0)
        qd[:2] = qd[2]; qdd[:3] = 0.0                # quiet start
        self.q, self.qd, self.qdd = q, qd, qdd

        # Cartesian references: analytic on the path, from the joint
        # reference (x = fk, v = J qd, a = J qdd + Jdot qd) on the approach
        self.p = np.zeros((N, 3)); self.v = np.zeros((N, 6)); self.a = np.zeros((N, 6))
        self.R = np.zeros((N, 3, 3))
        for i in range(N):
            if i < na:
                fr = model._bodies(q[i])
                J = model.jacobian(q[i], fr)
                self.p[i] = fr[2][:3, 3]
                self.R[i] = fr[2][:3, :3]
                self.v[i] = J @ qd[i]
                self.a[i] = J @ qdd[i] + model.jdot_qd(q[i], qd[i], fr)
            else:
                p, v, a = cart((i - na) * dt)
                self.p[i], self.R[i] = p, self.R_hold
                self.v[i, :3], self.a[i, :3] = v, a
        self.na = na
        self.closure = float(np.max(np.abs(q[-1] - q[na])))   # joint mismatch end vs start of lap

    def index(self, t):
        """Grid index for time t; after the first pass the path replays."""
        if t < self.t[-1]:
            return int(t / self.dt)
        if self.draw_t == 0.0:
            return len(self.t) - 1
        tl = (t - self.approach_t) % self.lap
        return self.na + int(tl / self.dt)

    def drawing(self, t):
        """True while the tool is on the path (not approaching, not holding)."""
        if self.draw_t == 0.0:
            return t > 1.0
        if t < self.approach_t:
            return False
        tl = (t - self.approach_t) % self.lap
        return tl <= self.draw_t


# ==========================================================================
class TorqueController:

    def __init__(self, law: str, model: Model, ref: Reference, q0):
        if law not in LAWS:
            raise ValueError(f"unknown law '{law}', choose from {', '.join(LAWS)}")
        self.law = law
        self.model = model
        self.ref = ref
        self.q_post = ref.q_home.copy()
        self.xi = np.zeros(7)                      # PID integrator states
        self.ei = np.zeros(7)
        self.t_prev = None
        if law in ('ijc', 'rmrc'):
            self.xi = model.gravity(np.asarray(q0, float))   # preload: hold torque
        # inverse-dynamics gains
        if law in ('op_pd_g', 'op_pd_gx'):
            fr0 = model._bodies(ref.q_home)
            J0 = model.jacobian(ref.q_home, fr0)
            L0 = np.linalg.inv(J0 @ np.linalg.solve(model.mass(ref.q_home, fr0), J0.T))
            L0 = 0.5 * (L0 + L0.T)
            self.KX, self.DX = WX ** 2 * L0, 2.0 * WX * L0
        if law == 'id_pid':
            self.kp, self.kd, self.ki = 3 * WC ** 2, 3 * WC, WC ** 3
        else:
            self.kp, self.kd, self.ki = WC ** 2, 2 * WC, 0.0

    def compute(self, t, q, w):
        """Torque for measured angles q and rates w at time t (s)."""
        m = self.model
        dt = 0.0 if self.t_prev is None else max(0.0, min(t - self.t_prev, 0.05))
        self.t_prev = t
        k = self.ref.index(t)
        qr, qdr, qddr = self.ref.q[k], self.ref.qd[k], self.ref.qdd[k]
        fr = m._bodies(q)
        law = self.law

        if law in ('pd', 'pd_g', 'id_pd', 'id_pid', 'ijc'):
            e = qr - q
            ed = qdr - w
            if law == 'pd':
                u = KP_J * e + KD_J * ed
            elif law == 'pd_g':
                u = m.gravity(q, fr) + KP_J * e + KD_J * ed
            elif law == 'ijc':
                u = KP_J * e + KD_J * ed + self.xi
                self.xi = np.clip(self.xi + KI_J * e * dt, -TAU_MAX, TAU_MAX)
            else:
                self.ei += e * dt
                y = qddr + self.kd * ed + self.kp * e + self.ki * self.ei
                u = m.mass(q, fr) @ y + m.bias(q, w, fr)
            return np.clip(u, -TAU_MAX, TAU_MAX)

        # ---- operational space -----------------------------------------------
        Te = fr[2]
        J = m.jacobian(q, fr)
        ex = np.concatenate([self.ref.p[k] - Te[:3, 3], orientation_error(self.ref.R[k], Te[:3, :3])])
        xd = J @ w
        exd = self.ref.v[k] - xd
        Jp = pinv(J)
        N = np.eye(7) - Jp @ J                     # null-space projector

        if law == 'rmrc':
            dq = Jp @ ex + N @ (0.5 * (self.q_post - q))     # J# (x_d - x), elbow held
            qdr_c = Jp @ self.ref.v[k]
            u = KP_J * dq + KD_J * (qdr_c - w) + self.xi
            self.xi = np.clip(self.xi + KI_J * dq * dt, -TAU_MAX, TAU_MAX)
        elif law in ('op_pd_g', 'op_pd_gx'):
            M = m.mass(q, fr)
            MiJt = np.linalg.solve(M, J.T)
            Lam = np.linalg.inv(J @ MiJt)
            Nt = np.eye(7) - J.T @ Lam @ MiJt.T    # dynamically consistent: no task force
            if law == 'op_pd_g':
                u = m.gravity(q, fr) + J.T @ (self.KX @ ex) + KD_J * (Jp @ self.ref.v[k] - w)
                u = u + Nt @ (KN_TAU * (self.q_post - q))
            else:
                u = m.gravity(q, fr) + J.T @ (self.KX @ ex + self.DX @ exd)
                u = u + Nt @ (KN_TAU * (self.q_post - q) - KD_J * w)
        else:  # op_id
            y = Jp @ (self.ref.a[k] - m.jdot_qd(q, w, fr) + self.kd * exd + self.kp * ex) \
                + N @ (KN * (self.q_post - q) - DN * w)
            u = m.mass(q, fr) @ y + m.bias(q, w, fr)
        return np.clip(u, -TAU_MAX, TAU_MAX)
