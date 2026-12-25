"""Every motion-control law of the course slides (Control.pdf), on the MuJoCo plant.

The same laws, gains and reference as the ROS 2 torque controller
(4 ROS2/.../iiwa_torque_controller.py, law:=...), run here without ROS: the
controller computes a torque every 2 ms from the measured state and the plant
applies it over the next 2 ms (exactly the lock-step ROS loop). The controller's
model is the URDF (iiwa_dynamics.py); the plant is the CAD model (iiwa_cad.xml).

    python run_control_laws.py                  all nine laws + the slide-16 hold test  ~6 min
    python run_control_laws.py op_id,pd_g       just these
    python run_control_laws.py --delay 2        the same with a 2-step (4 ms) loop delay

Writes results/control_laws.json. The table it prints is the one in the report
(Section 9.11) and matches run_control_laws.sh over ROS 2 to 0.02 mm.
"""
import argparse, json, os, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.chdir(HERE)
import numpy as np
import mujoco
from iiwa_dynamics import Model
from iiwa_control_laws import Reference, TorqueController, LAWS, DESCRIPTION, TAU_MAX, KP_J

S = np.array([1, 1, -1, -1, -1, -1, -1.0])          # q_CAD = S q_URDF
HOME = np.deg2rad([20.11, 39.14, 9.59, -50.22, -22.89, 49.55, -12.28])
FC, SUB = 500.0, 2e-4                               # controller rate, physics step


def run(model, ref, law, T, delay=1, record=None):
    m = mujoco.MjModel.from_xml_path('iiwa_cad.xml')
    m.opt.timestep = SUB
    m.opt.integrator = mujoco.mjtIntegrator.mjINT_RK4
    d = mujoco.MjData(m)
    d.qpos[:7] = S * HOME
    mujoco.mj_forward(m, d)
    c = TorqueController(law, model, ref, HOME)
    nsub = int(round(1 / FC / SUB))
    queue = [model.gravity(HOME)] * delay
    err, taus = [], []
    for k in range(int(T * FC)):
        t = k / FC
        q, w = S * d.qpos[:7], S * d.qvel[:7]
        if record is not None:
            record.append(d.qpos[:7].copy())
        queue.append(c.compute(t, q, w))
        tau = queue.pop(0)
        d.ctrl[:7] = S * np.clip(tau, -TAU_MAX, TAU_MAX)
        for _ in range(nsub):
            mujoco.mj_step(m, d)
        if not np.all(np.isfinite(d.qpos)):
            return {'unstable': True}
        if ref.draw_t and ref.drawing(t) and ref.approach_t + ref.lap < t < ref.approach_t + 2 * ref.lap:
            err.append(1e3 * np.linalg.norm(model.tool(q)[:3, 3] - ref.p[ref.index(t)]))
            taus.append(tau)
    out = {'q_end': (S * d.qpos[:7]).tolist()}
    if err:
        out.update(mean=float(np.mean(err)), max=float(np.max(err)), n=len(err),
                   peak_tau=np.abs(taus).max(0).round(1).tolist())
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('laws', nargs='?', default=','.join(LAWS))
    ap.add_argument('--delay', type=int, default=1, help='loop delay in 2 ms steps (ROS lock-step = 1)')
    a = ap.parse_args()
    model = Model('kuka_iiwa14.urdf')
    t0 = time.time()
    star = Reference(model, HOME, path='star')
    print(f'reference built in {time.time() - t0:.1f} s | star 80 mm, 2 s strokes, second lap scored\n')
    print(f"{'law':9s} {'what it is':58s} {'mean mm':>9s} {'max mm':>9s}")
    res = {}
    for law in a.laws.split(','):
        t1 = time.time()
        r = run(model, star, law, star.approach_t + 2 * star.lap, a.delay)
        res[law] = r
        if r.get('unstable'):
            print(f'{law:9s} {DESCRIPTION[law]:58s} {"unstable":>19s}')
        else:
            print(f"{law:9s} {DESCRIPTION[law]:58s} {r['mean']:9.2f} {r['max']:9.2f}   ({time.time() - t1:.0f} s)",
                  flush=True)
    if a.laws == ','.join(LAWS):
        hold = Reference(model, HOME, path='hold')
        print('\nholding the home pose, q - q_d in degrees:')
        for law in ('pd', 'pd_g'):
            q = np.array(run(model, hold, law, 10.0, a.delay)['q_end'])
            e = np.rad2deg(q - HOME)
            line = f'  {law:5s} measured   ' + ' '.join(f'{v:+7.3f}' for v in e)
            if law == 'pd':
                line += '\n        slide 16   ' + ' '.join(f'{v:+7.3f}' for v in np.rad2deg(-model.gravity(q) / KP_J))
            sag = 1e3 * np.linalg.norm(model.tool(q)[:3, 3] - model.tool(HOME)[:3, 3])
            print(line + f'   | tool off by {sag:.2f} mm')
            res['hold_' + law] = {'q_minus_qd_deg': e.round(4).tolist(), 'tool_mm': sag}
    os.makedirs('results', exist_ok=True)
    json.dump(res, open('results/control_laws.json', 'w'), indent=1)
    print('\nsaved results/control_laws.json')


if __name__ == '__main__':
    main()
