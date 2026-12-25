"""Offline emulation of the ROS 2 closed loop (iiwa_controller.py <-> plant).

The controller logic is a line-for-line transcription of iiwa_controller.py:
50 Hz ticks, the approach in joint space, IK on the URDF for every tick of the
drawing, velocity feedforward q_cmd = q_des + (2/wn) qdot, per-lap statistics.
Messages are emulated with the same 50 Hz timing: the controller reads the
state the plant last published and its command takes effect at the next plant
step.

Two plants:
  ideal   : iiwa_plant.py, seven independent critically damped joints
  mujoco  : the coupled CAD model in MuJoCo, driven by the project's joint
            servo (IJC gains, integrator preloaded with gravity); angles
            converted between the URDF and CAD joint conventions
"""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.chdir(HERE)

import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import mujoco
from iiwa_kinematics import Chain, quintic, star_points
import iiwa_mujoco as im

HOME_DEG = [20.11, 39.14, 9.59, -50.22, -22.89, 49.55, -12.28]
WN = 2.0 * np.pi * np.array([1.5, 1.5, 2.0, 2.0, 3.0, 3.0, 3.0])
S = im.S_DH                                   # q_cad = S * q_urdf (S is its own inverse)


class IdealPlant:
    def __init__(self, q0):
        self.q = q0.copy(); self.qd = np.zeros(7); self.cmd = q0.copy()

    def advance(self, T):
        dt = 1 / 200.0
        for _ in range(int(round(T / dt))):
            e = self.cmd - self.q
            qdd = WN ** 2 * e - 2.0 * WN * self.qd
            self.qd = np.clip(self.qd + qdd * dt, -2.0, 2.0)
            self.q = self.q + self.qd * dt

    def state(self):
        return self.q.copy()


class MujocoPlant:
    """Coupled CAD dynamics; the joint servo the robot cabinet would run."""
    def __init__(self, q0_urdf, servo='ijc', xml='iiwa_cad.xml', dt=2e-4):
        im.load_gains(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'gains.mat'))
        self.p = im.Plant(xml=xml, timestep=dt)
        self.m, self.d = self.p.m, self.p.d
        mujoco.mj_resetData(self.m, self.d)
        q0 = S * q0_urdf
        self.d.qpos[:7] = q0; mujoco.mj_forward(self.m, self.d)
        self.cmd = q0.copy()
        self.servo = servo
        self.xI = self.p.gravity(q0)            # integrator preloaded with gravity, as in the Simulink model
        self.xC = np.zeros(7)
        self.peak = np.zeros(7)

    def set_command(self, q_urdf):
        self.cmd = S * q_urdf

    def advance(self, T):
        dt = self.m.opt.timestep
        for _ in range(int(round(T / dt))):
            q, w = self.d.qpos[:7].copy(), self.d.qvel[:7].copy()
            e = self.cmd - q
            if self.servo == 'ijc':
                tau = im.KP * e - im.KD * w + self.xI
                self.xI = np.clip(self.xI + im.KI * e * dt, -im.TAU_MAX, im.TAU_MAX)
            else:                                # 'ctc_i' regulation to the latest set-point
                M, h = self.p.model_terms(q, w)
                tau = M @ (-3 * im.WC * w + 3 * im.WC ** 2 * e + im.WC ** 3 * self.xC) + h
                self.xC += e * dt
            u = np.clip(tau, -im.TAU_MAX, im.TAU_MAX)
            self.peak = np.maximum(self.peak, np.abs(u))
            self.d.ctrl[:7] = u
            mujoco.mj_step(self.m, self.d)

    def state(self):
        return S * self.d.qpos[:7].copy()


def run_loop(plant_kind, feedforward=True, urdf='kuka_iiwa14.urdf', radius=0.08, stroke_t=2.0,
             approach_t=3.0, laps=2, servo='ijc'):
    chain = Chain(urdf)
    q_home = np.deg2rad(HOME_DEG)
    T_home = chain.fk(q_home)
    R_hold = T_home[:3, :3].copy()
    P = star_points(T_home[:3, 3].copy(), radius); n_seg = 5
    draw_t = n_seg * stroke_t

    plant = IdealPlant(q_home) if plant_kind == 'ideal' else MujocoPlant(q_home, servo=servo)
    q_meas = plant.state()                     # what the plant last published
    q_ik = q_home.copy(); q_des_prev = None
    t = 0.0; lap = 0; laps_stats = []
    emax = esum = 0.0; en = 0
    dt = 1 / 50.0
    total = approach_t + draw_t

    def desired(tt):
        if tt < approach_t: return P[0]
        u = (tt - approach_t) / stroke_t
        if u >= n_seg: return P[n_seg]
        seg = int(u); s = quintic(u - seg)
        return P[seg] + s * (P[seg + 1] - P[seg])

    while lap < laps:
        t += dt
        if t > total + 1.0:
            laps_stats.append((emax, esum / max(en, 1), en)); lap += 1
            t = approach_t; emax = esum = 0.0; en = 0; q_des_prev = None
            if lap >= laps: break
        p_des = desired(t)
        T = np.eye(4); T[:3, :3] = R_hold; T[:3, 3] = p_des
        if t < approach_t:
            s = quintic(t / approach_t)
            q_target = chain.ik(T, q_home, iters=100)[0]
            q_des = q_home + s * (q_target - q_home); q_ik = q_target; q_des_prev = None
        else:
            q_des = chain.ik(T, q_ik, iters=60, tol=1e-10)[0]; q_ik = q_des
            p_act = chain.fk(q_meas)[:3, 3]
            e = 1e3 * float(np.linalg.norm(p_act - p_des))
            emax = max(emax, e); esum += e; en += 1
        if feedforward and q_des_prev is not None:
            q_cmd = q_des + (2.0 / WN) * (q_des - q_des_prev) * 50.0
        else:
            q_cmd = q_des
        q_des_prev = q_des.copy()
        # message to the plant; it acts on it for the next 20 ms, then publishes
        if plant_kind == 'ideal':
            plant.cmd = q_cmd
        else:
            plant.set_command(q_cmd)
        plant.advance(dt)
        q_meas = plant.state()
    peak = getattr(plant, 'peak', None)
    return laps_stats, peak


if __name__ == '__main__':
    import json
    out = {}
    for kind, servo in (('ideal', 'ijc'), ('mujoco', 'ijc'), ('mujoco', 'ctc_i')):
        for ff in (True, False):
            stats, peak = run_loop(kind, ff, servo=servo)
            mx, mean, n = stats[-1]
            out[f'{kind}|{servo}|ff={ff}'] = dict(max=mx, mean=mean, n=n, laps=[list(s) for s in stats],
                                          peak_ratio=None if peak is None else float(np.max(peak / im.TAU_MAX)))
            print(f'{kind:7s} {servo:5s} feedforward {"ON " if ff else "OFF"}: lap 2 max {mx:7.2f} mm, mean {mean:6.2f} mm '
                  f'({n} samples) | lap 1 mean {stats[0][1]:.2f}'
                  + ('' if peak is None else f' | peak torque {100*np.max(peak/im.TAU_MAX):.1f} %'), flush=True)
    json.dump(out, open('results/ros_loop_emulation.json', 'w'), indent=1)
