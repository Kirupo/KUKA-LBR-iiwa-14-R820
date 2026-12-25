"""Full MuJoCo replication of the MATLAB controller study + errors at the torch tip."""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.chdir(HERE)

import sys, time, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import iiwa_mujoco as im

im.load_gains('gains.mat')
P = im.Plant(timestep=2e-4)

MATLAB = {  # from summary_trajectories.csv and results_star_compare.csv
    ('IJC', 'A_joint_space'):    dict(max=37.5517, rms=16.1172, main=37.5517, final=0.04132, jerr=0.029936, peak=0.10609),
    ('IJC', 'B_cartesian_line'): dict(max=45.8626, rms=16.3535, main=9.49377, final=0.19758, jerr=0.036231, peak=0.12388),
    ('PDG', 'A_joint_space'):    dict(max=9.27214, rms=4.49564, main=9.27214, final=8.55e-6, jerr=0.009478, peak=0.10335),
    ('PDG', 'B_cartesian_line'): dict(max=13.7280, rms=5.14032, main=1.50420, final=9.45e-5, jerr=0.017399, peak=0.12158),
    ('CTC', 'A_joint_space'):    dict(max=0.009322, rms=0.003975, main=0.009322, final=7.7e-12, jerr=5.93e-5, peak=0.10174),
    ('CTC', 'B_cartesian_line'): dict(max=0.017592, rms=0.006312, main=0.004642, final=4.0e-12, jerr=4.66e-5, peak=0.11980),
    ('IJC', 'star'): dict(max=5.93632), ('PDG', 'star'): dict(max=7.26307), ('CTC', 'star'): dict(max=0.0098479),
}

t0 = time.time()
trajs = [im.traj_A(), im.traj_B(P), im.traj_star(P)]
print(f'trajectories built in {time.time() - t0:.1f} s; star IK worst residual {trajs[2]["ikerr"]:.2e}')

rows, logs = [], {}
for tr in trajs:
    for c in ('IJC', 'PDG', 'CTC'):
        t0 = time.time()
        t, Q, U = im.simulate(P, tr, c)
        Qr = np.array([[np.interp(tt, tr['t'], tr['q'][:, j]) for j in range(7)] for tt in t])
        jerr = np.abs(Qr - Q).max()
        peak = np.max(np.abs(U).max(0) / im.TAU_MAX)
        res = dict(controller=c, trajectory=tr['name'], jerr=jerr, peak=peak, wall=time.time() - t0)
        for site in ('ee_matlab', 'tcp', 'tip'):
            stride = 20 if tr['name'] == 'star' else 10
            te, err, pd, pm = im.tool_errors(P, tr, t, Q, stride=stride, site=site)
            lo, hi = tr['main']
            ph = (te >= lo - 1e-9) & (te <= hi + 1e-9)
            if tr['name'] == 'star':
                res[site] = dict(max=err[ph].max(), rms=float(np.sqrt(np.mean(err[ph] ** 2))))
            else:
                res[site] = dict(max=err.max(), rms=float(np.sqrt(np.mean(err ** 2))), main=err[ph].max(), final=err[-1])
            if site == 'ee_matlab':
                logs[(c, tr['name'])] = dict(t=t, Q=Q, U=U, te=te, err=err, pd=pd, pm=pm, Qr=Qr)
            if site == 'tip':
                logs[(c, tr['name'])].update(tip_err=err, tip_pd=pd, tip_pm=pm)
        rows.append(res)
        e = res['ee_matlab']; ml = MATLAB[(c, tr['name'])]
        if tr['name'] == 'star':
            print(f"{c} {tr['name']:17s} drawing max {e['max']:9.4f} mm (MATLAB {ml['max']:9.4f}) | tip max {res['tip']['max']:9.4f} | {res['wall']:.1f}s")
        else:
            print(f"{c} {tr['name']:17s} max {e['max']:9.4f} (MATLAB {ml['max']:9.4f}) rms {e['rms']:8.4f} ({ml['rms']:8.4f}) "
                  f"main {e['main']:8.4f} ({ml['main']:8.4f}) final {e['final']:.2e} | jerr {jerr:.2e} ({ml['jerr']:.2e}) "
                  f"peak {100 * peak:5.2f}% ({100 * ml['peak']:5.2f}) | tip max {res['tip']['max']:8.4f} | {res['wall']:.1f}s")

np.save('study_logs.npy', {f'{k[0]}|{k[1]}': v for k, v in logs.items()}, allow_pickle=True)
json.dump(rows, open('results/study_results.json', 'w'), indent=1, default=float)
np.save('study_trajs.npy', trajs, allow_pickle=True)
print('saved study_results.json, study_logs.npy')
