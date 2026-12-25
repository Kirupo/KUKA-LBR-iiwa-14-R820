"""Watch the iiwa in MuJoCo's interactive viewer.

    python view_mujoco.py                      star, computed torque
    python view_mujoco.py --ctrl IJC           star, independent joint PID
    python view_mujoco.py --path line          the 100 mm weld line
    python view_mujoco.py --payload 2          a 2 kg load the controller does not know about
    python view_mujoco.py --payload 2 --ctrl CTC_I    ... and the integral fix
    python view_mujoco.py --contact            torch tip touching a plate, stop on detection
    python view_mujoco.py --law op_id          any control law of the course slides (torque level):
                                               ijc rmrc pd pd_g id_pd id_pid op_pd_g op_pd_gx op_id

Controllers: IJC, PDG, CTC, CTC_I. The run is simulated first (about 10-40 s),
then replayed in real time in a window you can rotate with the mouse. The grey
line is the commanded tool path, the orange line the path the torch tip really
took. The replay loops until you close the window.

Needs:  pip install mujoco numpy scipy
"""
import argparse, os, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.chdir(HERE)
import numpy as np
import mujoco
import mujoco.viewer
import iiwa_mujoco as im
import build_mjcf as bm


def add_line(scn, pts, rgba, width):
    for a, b in zip(pts[:-1], pts[1:]):
        if scn.ngeom >= scn.maxgeom - 1:
            return
        g = scn.geoms[scn.ngeom]
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.zeros(9),
                            np.array(rgba, np.float32))
        mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, width, a, b)
        scn.ngeom += 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ctrl', default='CTC', choices=['IJC', 'PDG', 'CTC', 'CTC_I'])
    ap.add_argument('--path', default='star', choices=['star', 'line', 'joint'])
    ap.add_argument('--payload', type=float, default=0.0, help='unmodelled payload at the torch (kg)')
    ap.add_argument('--contact', action='store_true', help='touch-sensing demo against a plate')
    ap.add_argument('--speed', type=float, default=1.0, help='replay speed, e.g. 0.5 = half speed')
    ap.add_argument('--law', default=None,
                    help='a control law of the slides: ijc rmrc pd pd_g id_pd id_pid op_pd_g op_pd_gx op_id')
    a = ap.parse_args()
    im.load_gains('gains.mat')

    if a.law:
        import run_control_laws as rcl
        from iiwa_dynamics import Model
        model = Model('kuka_iiwa14.urdf')
        print(f'building the star reference, then simulating law {a.law} ...')
        ref = rcl.Reference(model, rcl.HOME, path='star')
        Q2 = []
        r = rcl.run(model, ref, a.law, ref.approach_t + 2 * ref.lap, record=Q2)
        print(f"tool error on the second lap: mean {r['mean']:.2f} mm, max {r['max']:.2f} mm" if 'mean' in r
              else 'unstable')
        Q2 = np.array(Q2)
        Q = np.repeat(Q2, 2, axis=0)                        # 2 ms samples -> 1 ms frames
        t = np.arange(len(Q)) * 1e-3
        m = mujoco.MjModel.from_xml_path('iiwa_cad.xml')
        # replay the approach and ONE lap; the orange trail starts when the torch reaches the star
        k_end = int((ref.approach_t + ref.draw_t + 1.0) * 1000)
        Q, t = Q[:k_end], t[:k_end]
        trail_k0 = int(ref.approach_t * 1000)
        tip_path = np.array([model.tool(rcl.S * q)[:3, 3] for q in Q[::20]])
        cmd_path = ref.p[ref.na::20]
        look = (cmd_path.mean(0), 1.4, 180)                 # camera facing the star
    elif a.contact:
        import run_contact as rc
        print('simulating the torch approaching a plate, stopping when contact is detected ...')
        Q, L, tc, td = rc_states(rc)
        print(f'contact at {tc:.4f} s, detected {1000 * (td - tc):.1f} ms later; '
              f'peak force {np.linalg.norm(L["F"], axis=1).max():.1f} N')
        m = rc.plant.m
        t = np.arange(len(Q)) * 1e-3
        tip_path = np.array(L['tip'])[::20]
        cmd_path = None
    else:
        nominal = im.Plant(timestep=2e-4)
        plant = im.Plant(xml_text=bm.build(payload=a.payload), timestep=2e-4) if a.payload > 0 else nominal
        tr = {'star': lambda: im.traj_star(nominal), 'line': lambda: im.traj_B(nominal),
              'joint': im.traj_A}[a.path]()
        print(f'simulating {a.path} with {a.ctrl}' + (f' and an unmodelled {a.payload:g} kg payload' if a.payload else '') + ' ...')
        t, Q, U = im.simulate(plant, tr, a.ctrl, model=nominal)
        m = plant.m
        te, err, _, _ = im.tool_errors(nominal, tr, t, Q, stride=10, site='tip')
        peak = 100 * np.max(np.abs(U).max(0) / im.TAU_MAX)
        seg = {'star': (2.5, 9.0), 'line': (2.5, 4.5)}.get(a.path)   # same task windows as run_robust.py
        if seg:
            on = (te >= seg[0] - 1e-9) & (te <= seg[1] + 1e-9)
            task = 'while drawing' if a.path == 'star' else 'on the seam'
            print(f'torch-tip error {task}: max {err[on].max():.3f} mm  (Chapter 10 tables use this figure)')
            print(f'torch-tip error over the whole run, approach included: max {err.max():.3f} mm')
        else:
            print(f'max torch-tip error {err.max():.3f} mm')
        print(f'peak torque {peak:.1f} % of the axis limit')
        tip_path = np.array([im.site_pos(nominal, q, 'tip') for q in Q[::20]])
        cmd_path = np.array([im.site_pos(nominal, np.array([np.interp(tt, tr['t'], tr['q'][:, j]) for j in range(7)]), 'tip')
                             for tt in t[::20]])
        t_tip = t[::20]

    if 'trail_k0' not in locals():
        trail_k0 = 0
    if 'look' not in locals():
        look = (np.array([0, 0, 0.7]), 2.2, 150)
    d = mujoco.MjData(m)
    print(f'replaying at {a.speed:g}x -- the orange trail is the torch, grey is the commanded path. '
          f'Close the window or Ctrl+C to stop.')
    with mujoco.viewer.launch_passive(m, d) as v:
        v.cam.distance, v.cam.azimuth, v.cam.elevation = look[1], look[2], -15
        v.cam.lookat[:] = 0.5 * look[0] + 0.5 * np.array([0, 0, 0.7]) if look[1] < 2 else look[0]
        while v.is_running():
            t0 = time.time()
            for k in range(0, len(Q), 20):
                if not v.is_running():
                    break
                d.qpos[:7] = Q[k]
                mujoco.mj_forward(m, d)
                with v.lock():
                    v.user_scn.ngeom = 0
                    if cmd_path is not None:
                        add_line(v.user_scn, cmd_path[::2], [0.15, 0.15, 0.15, 0.35], 0.0010)
                    n0, n = trail_k0 // 20, k // 20 + 1
                    if n - n0 > 1:
                        add_line(v.user_scn, tip_path[n0:n][::2], [0.95, 0.35, 0.1, 1], 0.0025)
                v.sync()
                lag = t[k] / a.speed - (time.time() - t0)
                if lag > 0:
                    time.sleep(lag)
            time.sleep(1.0)


def rc_states(rc):
    """Run the contact demo once, keeping the joint angles every 1 ms for the replay."""
    Q = []
    orig_step = mujoco.mj_step
    def step(mm, dd):
        if len(Q) * 5 <= int(round(dd.time / mm.opt.timestep)):
            Q.append(dd.qpos[:7].copy())
        orig_step(mm, dd)
    rc.mujoco.mj_step = step
    try:
        L, tc, td = rc.run(True, 0.5)
    finally:
        rc.mujoco.mj_step = orig_step
    return np.array(Q), L, tc, td


if __name__ == '__main__':
    main()
