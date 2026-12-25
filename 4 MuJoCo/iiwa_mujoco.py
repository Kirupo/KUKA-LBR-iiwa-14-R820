"""MuJoCo replication of the MATLAB/Simulink controller study (Chapter 8).

The plant is iiwa_cad.xml, built straight from the CAD export and verified to
match the Simscape model to machine precision. Joint angles use the CAD
(Simscape) joint convention, the same as every MATLAB script.

Controllers reproduce the Simulink model block for block:
  IJC  tau_i = Kp e - Kd w + x_I + ff,  dx_I/dt = Ki e,  x_I(0) = g0, |x_I| <= tau_max
       ff = Kd qd_r + Jhat qdd_r            (trajectory mode, Jhat = Kp / wn^2)
  PDG  tau = Kp e + Kd (qd_r - w) + g(q)
  CTC  tau = M(q) (qdd_r + Kdc (qd_r - w) + Kpc e) + C(q,w) w + g(q)
followed by saturation at the axis limits.
"""
import numpy as np
import mujoco
from scipy.interpolate import CubicSpline, PchipInterpolator

# ----------------------------------------------------------------- constants
Q0 = np.deg2rad([-10.565359187998235, -6.1688604270190073, -17.998045379171863,
                 -27.011472010019741, 12.850044417082293, -0.37248585513441757,
                 7.8595108263829392])
TAU_MAX = np.array([320, 320, 176, 176, 110, 40, 40.0])
WN = 2 * np.pi * np.array([1.5, 1.5, 2, 2, 3, 3, 3])
KP = np.array([300.16, 341.33, 109.39, 107.47, 7.6532, 7.1204, 0.16165])
KD = np.array([63.695, 72.432, 17.410, 17.105, 0.81203, 0.75550, 0.017151])
KI = np.array([565.78, 643.39, 274.93, 270.11, 28.852, 26.843, 0.60940])
G0 = np.array([4.4409e-16, 13.587, -0.30938, 9.5544, -0.18839, -0.56559, -3.2990e-4])
WC = 2 * np.pi * 2.5
KPC, KDC = WC ** 2, 2 * WC
JHAT = KP / WN ** 2
S_DH = np.array([1, 1, -1, -1, -1, -1, -1.0])   # q_DH = S_DH * q_CAD


def load_gains(path=None):
    """Overwrite the defaults with the exact values in gains.mat if available."""
    global KP, KD, KI, G0, JHAT
    if path is None:
        return
    from scipy.io import loadmat
    g = loadmat(path)
    KP, KD, KI, G0 = (np.ravel(g[k]).astype(float) for k in ('Kp', 'Kd', 'Ki', 'g0'))
    JHAT = KP / WN ** 2


def qu(u):  return 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5
def qu1(u): return 30 * u ** 2 - 60 * u ** 3 + 30 * u ** 4
def qu2(u): return 60 * u - 180 * u ** 2 + 120 * u ** 3


# ------------------------------------------------------------------ the model
class Plant:
    def __init__(self, xml='iiwa_cad.xml', timestep=2e-4, integrator='RK4', xml_text=None, site='ee_matlab'):
        self.m = mujoco.MjModel.from_xml_string(xml_text) if xml_text else mujoco.MjModel.from_xml_path(xml)
        self.m.opt.timestep = timestep
        self.m.opt.integrator = getattr(mujoco.mjtIntegrator, 'mjINT_' + integrator.upper())
        self.d = mujoco.MjData(self.m)
        self.tcp = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SITE, site)
        self.sites = {n: mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SITE, n) for n in ('ee_matlab', 'tcp', 'tip')}
        self._k = mujoco.MjData(self.m)           # scratch data for kinematics / model terms

    # kinematics on a scratch copy, so the simulation state is never disturbed
    def fk(self, q):
        self._k.qpos[:7] = q
        mujoco.mj_kinematics(self.m, self._k)
        mujoco.mj_comPos(self.m, self._k)
        return self._k.site_xpos[self.tcp].copy(), self._k.site_xmat[self.tcp].reshape(3, 3).copy()

    def jac(self, q):
        self.fk(q)
        jp = np.zeros((3, self.m.nv)); jr = np.zeros((3, self.m.nv))
        mujoco.mj_jacSite(self.m, self._k, jp, jr, self.tcp)
        return jp[:, :7], jr[:, :7]

    def model_terms(self, q, w):
        """M(q) and C(q,w)w + g(q) for the controller, from this model."""
        k = self._k
        k.qpos[:7] = q; k.qvel[:7] = w
        mujoco.mj_forward(self.m, k)
        M = np.zeros((self.m.nv, self.m.nv))
        mujoco.mj_fullM(self.m, k, M)
        return M[:7, :7], k.qfrc_bias[:7].copy()

    def gravity(self, q):
        return self.model_terms(q, np.zeros(7))[1]


def ik_dls(plant, Td_p, Td_R, q_seed, iters=40, tol=1e-9, lam=1e-4):
    """Damped least squares exactly as in the MATLAB scripts: e = [eo; ep]."""
    q = q_seed.copy()
    for _ in range(iters):
        p, R = plant.fk(q)
        ep = Td_p - p
        Re = Td_R @ R.T
        eo = 0.5 * np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])
        e = np.concatenate([eo, ep])
        if np.linalg.norm(e) < tol:
            break
        jp, jr = plant.jac(q)
        J = np.vstack([jr, jp])
        q = q + J.T @ np.linalg.solve(J @ J.T + lam * np.eye(6), e)
    return q, np.linalg.norm(e)


# ------------------------------------------------------------- trajectories
def traj_A():
    TA = 2.0
    t = np.arange(0, 4.0 + 1e-9, 1e-3)
    u = np.minimum(t / TA, 1)[:, None]
    dA = np.deg2rad([20, -15, 20, -20, 25, -20, 30])
    return dict(name='A_joint_space', t=t, q=Q0 + qu(u) * dA, qd=qu1(u) * dA / TA,
                qdd=qu2(u) * dA / TA ** 2, main=(0.0, TA))


def bent_pose():
    qS = Q0.copy(); qS[[1, 3, 5]] = [-0.5, -0.9, 0.6]
    return qS


def traj_B(plant):
    qS = bent_pose()
    tB = np.arange(0, 6.0 + 1e-9, 1e-3)
    tw = np.arange(0, 6.0 + 1e-9, 0.02)
    sw = qu(np.clip((tw - 2.5) / 2, 0, 1))
    p0, R0 = plant.fk(qS)
    Qw = np.zeros((len(tw), 7)); Qw[0] = qS; qk = qS.copy()
    for k in range(1, len(tw)):
        qk, _ = ik_dls(plant, p0 + sw[k] * np.array([0.10, 0, 0]), R0, qk, iters=30)
        Qw[k] = qk
    QB = np.zeros((len(tB), 7))
    i1 = tB < 2
    QB[i1] = Q0 + qu(tB[i1] / 2)[:, None] * (qS - Q0)
    QB[~i1] = CubicSpline(tw, Qw, axis=0)(tB[~i1])
    qd = np.gradient(QB, tB, axis=0); qdd = np.gradient(qd, tB, axis=0)
    return dict(name='B_cartesian_line', t=tB, q=QB, qd=qd, qdd=qdd, main=(2.5, 4.5))


def traj_star(plant, r=0.08, Tapp=2.0, Thold=0.5, Tstroke=1.2, Tfin=0.5):
    qS = bent_pose()
    p0, R0 = plant.fk(qS)
    kk = np.array([0, 2, 4, 1, 3, 0])
    ang = np.deg2rad(90 + 72 * kk)
    P = p0[:, None] + np.vstack([np.zeros(6), r * np.cos(ang), r * np.sin(ang)])
    Tdraw = 5 * Tstroke; Tend = Tapp + Thold + Tdraw + Tfin
    twd = np.arange(0, Tdraw + 1e-9, 0.02)
    Qd = np.zeros((len(twd), 7)); Pdes = np.zeros((len(twd), 3))
    qk = qS.copy(); ikerr = 0.0
    for k, tk in enumerate(twd):
        u = min(tk / Tstroke, 5); sg = min(int(np.floor(u)) + 1, 5)
        s = qu(min(u - (sg - 1), 1))
        pd = P[:, sg - 1] + s * (P[:, sg] - P[:, sg - 1])
        Pdes[k] = pd
        qk, e = ik_dls(plant, pd, R0, qk, iters=40)
        Qd[k] = qk; ikerr = max(ikerr, e)
    qStart = Qd[0]
    t = np.arange(0, Tend + 1e-9, 1e-3)
    Q = np.zeros((len(t), 7))
    i1 = t < Tapp
    i2 = (t >= Tapp) & (t < Tapp + Thold)
    i3 = (t >= Tapp + Thold) & (t <= Tapp + Thold + Tdraw)
    i4 = t > Tapp + Thold + Tdraw
    Q[i1] = Q0 + qu(t[i1] / Tapp)[:, None] * (qStart - Q0)
    Q[i2] = qStart
    Q[i3] = PchipInterpolator(twd, Qd, axis=0)(t[i3] - Tapp - Thold)
    Q[i4] = Qd[-1]
    qd = np.gradient(Q, t, axis=0); qdd = np.gradient(qd, t, axis=0)
    return dict(name='star', t=t, q=Q, qd=qd, qdd=qdd, main=(Tapp + Thold, Tend),
                P=P, Pdes=Pdes, ikerr=ikerr)


# --------------------------------------------------------------- simulation
def simulate(plant, traj, ctrl, model=None, use_ff=True, log_every=1, q_init=None):
    """Run one trajectory. ctrl in {'IJC','PDG','CTC'}.
    model: a second Plant used ONLY for the controller's M, C, g (default: the plant itself)."""
    m, d = plant.m, plant.d
    model = model or plant
    mujoco.mj_resetData(m, d)
    d.qpos[:7] = Q0 if q_init is None else q_init
    d.qvel[:7] = 0
    mujoco.mj_forward(m, d)
    t_ref, Qr, Qdr, Qddr = traj['t'], traj['q'], traj['qd'], traj['qdd']
    T_end = t_ref[-1]
    dt = m.opt.timestep
    n = int(round(T_end / dt))
    xI = G0.copy()
    xP = np.zeros(7)                                # PDG_I integral state (torque)
    xC = np.zeros(7)                                # CTC_I integral of the error (rad s)
    ff_on = use_ff
    out_t, out_q, out_u = [], [], []
    every = max(1, int(round(1e-3 / dt)))           # log at 1 ms, like the MATLAB grid
    for k in range(n + 1):
        t = k * dt
        q, w = d.qpos[:7].copy(), d.qvel[:7].copy()
        r = np.array([np.interp(t, t_ref, Qr[:, j]) for j in range(7)])
        rd = np.array([np.interp(t, t_ref, Qdr[:, j]) for j in range(7)])
        rdd = np.array([np.interp(t, t_ref, Qddr[:, j]) for j in range(7)])
        e = r - q
        if ctrl == 'IJC':
            ff = KD * rd + JHAT * rdd if ff_on else 0
            tau = KP * e - KD * w + xI + ff
        elif ctrl == 'PDG':
            tau = KP * e + KD * (rd - w) + model.gravity(q)
        elif ctrl == 'CTC':
            M, h = model.model_terms(q, w)
            tau = M @ (rdd + KDC * (rd - w) + KPC * e) + h
        elif ctrl == 'PDG_I':                       # PD + gravity + the IJC integral gains
            tau = KP * e + KD * (rd - w) + model.gravity(q) + xP
        elif ctrl == 'CTC_I':                       # computed torque, PID outer loop, triple pole at wc
            M, h = model.model_terms(q, w)
            tau = M @ (rdd + 3 * WC * (rd - w) + 3 * WC ** 2 * e + WC ** 3 * xC) + h
        else:
            raise ValueError(ctrl)
        u = np.clip(tau, -TAU_MAX, TAU_MAX)
        if k % every == 0:
            out_t.append(t); out_q.append(q); out_u.append(u)
        if k == n:
            break
        d.ctrl[:7] = u
        mujoco.mj_step(m, d)
        if ctrl == 'IJC':
            xI = np.clip(xI + KI * e * dt, -TAU_MAX, TAU_MAX)
        elif ctrl == 'PDG_I':
            xP = np.clip(xP + KI * e * dt, -TAU_MAX, TAU_MAX)
        elif ctrl == 'CTC_I':
            xC = xC + e * dt
    return np.array(out_t), np.array(out_q), np.array(out_u)


def site_pos(plant, q, name):
    plant._k.qpos[:7] = q
    mujoco.mj_kinematics(plant.m, plant._k)
    return plant._k.site_xpos[plant.sites[name]].copy()


def tool_errors(plant, traj, t, Qm, stride=10, site='ee_matlab'):
    """Tool error the way run_control_tests.m measures it: FK of reference vs FK of simulation."""
    idx = np.arange(0, len(t), stride)
    pd = np.array([site_pos(plant, np.array([np.interp(t[i], traj['t'], traj['q'][:, j]) for j in range(7)]), site) for i in idx])
    pm = np.array([site_pos(plant, Qm[i], site) for i in idx])
    return t[idx], 1000 * np.linalg.norm(pd - pm, axis=1), pd, pm
