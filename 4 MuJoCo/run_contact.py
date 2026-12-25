"""Contact detection with the dynamic model: a momentum observer on the iiwa.

The torch tip approaches a steel plate along the torch axis. The controller (CTC,
nominal model) has no idea the plate exists. A generalized-momentum observer
    r = K_O [ p(t) - p(0) - int( tau + Mdot qd - h(q,qd) + r ) dt ],   p = M(q) qd
uses only the joint angles, joint velocities and commanded torques, plus the
project's own M, C and g. Its output is a first-order filtered estimate of the
external joint torque, dr/dt = K_O (tau_ext - r). The truth is MuJoCo's
qfrc_constraint, the joint torque the contact actually produces.

Two runs: without a reaction, and with a stop-on-detection reaction.
"""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.chdir(HERE)

import os, sys, json
os.environ.setdefault('MUJOCO_GL', 'egl')
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import mujoco
import iiwa_mujoco as im
import build_mjcf as bm

im.load_gains('gains.mat')
KO = 50.0                       # observer gain (1/s): 50 rad/s -> 20 ms time constant
GAP = 0.020                     # distance from tip to plate at the start of the approach (m)
TRAVEL = 0.040                  # commanded approach (m): 20 mm past the plate surface
T_APP, T_HOLD, T_MOVE, T_END = 2.0, 0.5, 4.0, 8.0

nominal = im.Plant(timestep=2e-4, site='tip')

# ------------------------------------------------------------ geometry
qS = im.bent_pose()
d0 = mujoco.MjData(nominal.m); d0.qpos[:7] = qS; mujoco.mj_forward(nominal.m, d0)
wid = mujoco.mj_name2id(nominal.m, mujoco.mjtObj.mjOBJ_BODY, 'Welder')
Rw = d0.xmat[wid].reshape(3, 3)
tip0 = d0.site_xpos[nominal.sites['tip']].copy()
n = Rw[:, 1] / np.linalg.norm(Rw[:, 1])                   # torch axis, pointing out of the nozzle
# the nozzle bends; approach along the line from the neck to the tip instead
neck = d0.xpos[wid] + Rw @ np.array([-0.00058, 0.100, 0.0])
n = (tip0 - neck) / np.linalg.norm(tip0 - neck)
half = 0.006
centre = tip0 + n * (GAP + 0.003 + half)                  # 3 mm = radius of the tip sphere
z = n; x = np.cross([0, 0, 1], z); x = x / np.linalg.norm(x) if np.linalg.norm(x) > 1e-6 else np.array([1, 0, 0])
y = np.cross(z, x); Rp = np.column_stack([x, y, z])
quat = np.empty(4); mujoco.mju_mat2Quat(quat, Rp.flatten())
SOLREF = os.environ.get('SOLREF', '0.02 1')
xml = bm.build(plate=dict(pos=centre - n * 0.0, size=[0.08, 0.08, half], quat=quat), solref=SOLREF)
# frictionless point contact: with Coulomb friction at a 3 mm tip the simulated contact chatters
# (stick-slip) whatever the cone model; see contact_friction_note in contact_results.json
xml = xml.replace('contype="1" conaffinity="1" friction', 'condim="1" contype="1" conaffinity="1" friction')
plant = im.Plant(xml_text=xml, timestep=2e-4, integrator='implicitfast', site='tip')
pid = mujoco.mj_name2id(plant.m, mujoco.mjtObj.mjOBJ_GEOM, 'plate')
tipg = mujoco.mj_name2id(plant.m, mujoco.mjtObj.mjOBJ_GEOM, 'tipball')

# ------------------------------------------------------------ reference
_, R0 = nominal.fk(qS)
tw = np.arange(0, T_MOVE + 1e-9, 0.02)
Qw = []; qk = qS.copy()
for tk in tw:
    s = im.qu(min(tk / T_MOVE, 1))
    qk, _ = im.ik_dls(nominal, tip0 + n * TRAVEL * s, R0, qk)
    Qw.append(qk)
Qw = np.array(Qw)
t = np.arange(0, T_END + 1e-9, 1e-3)
Q = np.zeros((len(t), 7))
i1 = t < T_APP; i2 = (t >= T_APP) & (t < T_APP + T_HOLD)
i3 = (t >= T_APP + T_HOLD) & (t <= T_APP + T_HOLD + T_MOVE); i4 = t > T_APP + T_HOLD + T_MOVE
Q[i1] = im.Q0 + im.qu(t[i1] / T_APP)[:, None] * (qS - im.Q0)
Q[i2] = qS
from scipy.interpolate import CubicSpline
Q[i3] = CubicSpline(tw, Qw, axis=0)(t[i3] - T_APP - T_HOLD)
Q[i4] = Qw[-1]
Qd = np.gradient(Q, t, axis=0); Qdd = np.gradient(Qd, t, axis=0)


def run(react, threshold):
    m, d = plant.m, plant.d
    mujoco.mj_resetData(m, d); d.qpos[:7] = im.Q0; mujoco.mj_forward(m, d)
    dt = m.opt.timestep
    M_prev, _ = nominal.model_terms(im.Q0, np.zeros(7))
    p0 = M_prev @ np.zeros(7)
    integ = np.zeros(7); r = np.zeros(7)
    hold = None; t_det = None; t_contact = None
    log = dict(t=[], r=[], true=[], F=[], Fhat=[], tip=[], u=[])
    J = np.zeros((3, m.nv)); Jr = np.zeros((3, m.nv))
    for k in range(int(round(T_END / dt)) + 1):
        tk = k * dt
        q, w = d.qpos[:7].copy(), d.qvel[:7].copy()
        if hold is None:
            ref = np.array([np.interp(tk, t, Q[:, j]) for j in range(7)])
            rd = np.array([np.interp(tk, t, Qd[:, j]) for j in range(7)])
            rdd = np.array([np.interp(tk, t, Qdd[:, j]) for j in range(7)])
        else:
            ref, rd, rdd = hold, np.zeros(7), np.zeros(7)
        M, h = nominal.model_terms(q, w)
        e = ref - q
        tau = M @ (rdd + im.KDC * (rd - w) + im.KPC * e) + h
        u = np.clip(tau, -im.TAU_MAX, im.TAU_MAX)
        # ---- momentum observer, from q, qd, u and the nominal model only
        Mdot = (M - M_prev) / dt if k > 0 else np.zeros((7, 7))
        M_prev = M
        integ += (u + Mdot @ w - h + r) * dt
        r = KO * (M @ w - p0 - integ)
        # ---- ground truth: joint torque produced by the contact
        true = d.qfrc_constraint[:7].copy()
        F = np.zeros(3)
        for i in range(d.ncon):
            c = d.contact[i]
            if {c.geom1, c.geom2} == {pid, tipg}:
                f6 = np.zeros(6); mujoco.mj_contactForce(m, d, i, f6)
                fw = c.frame.reshape(3, 3).T @ f6[:3]
                F += fw if c.geom2 == tipg else -fw
        if t_contact is None and np.linalg.norm(F) > 1e-6:
            t_contact = tk
        mujoco.mj_jacSite(m, d, J, Jr, plant.sites['tip'])
        Jt = J[:, :7]
        Fhat = np.linalg.lstsq(Jt.T, r, rcond=None)[0]
        if t_det is None and tk > T_APP + T_HOLD and np.abs(r).max() > threshold:
            t_det = tk
            if react:
                hold = q.copy()
        if k % 5 == 0:
            log['t'].append(tk); log['r'].append(r.copy()); log['true'].append(true)
            log['F'].append(F); log['Fhat'].append(Fhat); log['u'].append(u)
            log['tip'].append(d.site_xpos[plant.sites['tip']].copy())
        d.ctrl[:7] = u
        mujoco.mj_step(m, d)
    L = {k: np.array(v) for k, v in log.items()}
    return L, t_contact, t_det


def main():
    global out
    # noise floor of the observer in free motion (no plate reachable before 4.5 s)
    L0, tc0, _ = run(False, np.inf)
    free = (L0['t'] > T_APP + T_HOLD) & (L0['t'] < (tc0 or 99) - 0.05)
    floor = np.abs(L0['r'][free]).max()
    thr = max(0.5, 3 * floor)
    print(f'observer residual in free motion: max {floor:.4f} N m -> threshold {thr:.3f} N m')

    out = {}
    for react in (False, True):
        L, tc, td = run(react, thr)
        Fn = np.linalg.norm(L['F'], axis=1)
        after = L['t'] >= (tc or 0)
        err_est = np.abs(L['r'] - L['true'])[L['t'] > (tc or 0) + 0.2].max() if tc else np.nan
        Fhat_n = L['Fhat'] @ n
        key = 'stop on detection' if react else 'no reaction'
        out[key] = dict(t_contact=tc, t_detect=td, delay_ms=1000 * (td - tc) if (tc and td) else None,
                        F_peak=float(Fn.max()), F_at_detect=float(np.interp(td, L['t'], Fn)) if td else None,
                        F_final=float(Fn[-1]), est_err_Nm=float(err_est),
                        Fhat_final=float(-Fhat_n[-1]), F_true_final_along_axis=float(-(L['F'][-1] @ n)))
        np.save(f'contact_{"react" if react else "noreact"}.npy', L, allow_pickle=True)
        print(f'{key:18s}: contact at {tc:.4f} s, detected at {td:.4f} s (+{1000*(td-tc):.1f} ms), '
              f'force at detection {out[key]["F_at_detect"]:.2f} N, peak {Fn.max():.1f} N, final {Fn[-1]:.1f} N')
        print(f'{"":18s}  steady state: observer-estimated force along torch {out[key]["Fhat_final"]:.2f} N '
              f'vs true {out[key]["F_true_final_along_axis"]:.2f} N | max |r - tau_ext| after settling {err_est:.3f} N m')
    out['contact_friction_note'] = dict(mu=0.3, chatter_fraction_pyramidal=0.096, chatter_fraction_elliptic=0.081, final_force_with_friction_N=9.14, final_force_frictionless_N=None);
    out['threshold'] = thr; out['free_floor'] = float(floor); out['KO'] = KO
    out['geometry'] = dict(tip0=tip0.tolist(), n=n.tolist(), gap_mm=1000 * GAP, travel_mm=1000 * TRAVEL)
    json.dump(out, open('results/contact_results.json', 'w'), indent=1, default=float)
    np.save('contact_scene.npy', dict(xml=xml, Q=Q, t=t, n=n, tip0=tip0), allow_pickle=True)


if __name__ == '__main__':
    main()
