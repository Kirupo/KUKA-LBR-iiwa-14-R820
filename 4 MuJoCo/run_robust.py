"""Robustness: the plant differs from the model the controllers were designed on.

The controllers (gains, and for PDG/CTC the model used for g, M and C) stay exactly
as designed on the nominal CAD model. Only the simulated robot changes.
Errors are measured at the torch tip, the point that actually welds.
"""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.chdir(HERE)

import sys, json, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import iiwa_mujoco as im
import build_mjcf as bm

im.load_gains('gains.mat')
nominal = im.Plant(timestep=2e-4)                     # the model the controller believes
trajs = np.load('study_trajs.npy', allow_pickle=True)
trB, trS = trajs[1], trajs[2]

FRIC = [5, 5, 3, 3, 2, 1, 1]                          # Coulomb, N m  (illustrative, ~1.5-2.5 % of axis limit)
VISC = [2, 2, 1, 1, 0.5, 0.3, 0.3]                    # viscous, N m s/rad
SCALE = 30.0 / 23.77                                  # catalogue mass / CAD mass

SCEN = [
    ('nominal',                     dict()),
    ('links 26 % heavier',          dict(mass_scale=[SCALE] * 9)),
    ('2 kg unmodelled payload',     dict(payload=2.0)),
    ('5 kg unmodelled payload',     dict(payload=5.0)),
    ('joint friction',              dict(friction=FRIC, damping=VISC)),
    ('all three (heavier+2kg+fric)', dict(mass_scale=[SCALE] * 9, payload=2.0, friction=FRIC, damping=VISC)),
]

CTRLS = sys.argv[1].split(',') if len(sys.argv) > 1 else ['IJC', 'PDG', 'CTC']
OUT = sys.argv[2] if len(sys.argv) > 2 else 'results/robust_results.json'
rows = []
for sname, kw in SCEN:
    plant = im.Plant(xml_text=bm.build(**kw), timestep=2e-4, integrator='RK4') if kw else nominal
    if kw.get('friction'):
        plant.m.opt.integrator = 3                      # implicitfast: stable with friction loss
    for tr, seg in ((trB, (2.5, 4.5)), (trS, (2.5, 9.0))):
        for c in CTRLS:
            t0 = time.time()
            t, Q, U = im.simulate(plant, tr, c, model=nominal)
            stride = 20 if tr['name'] == 'star' else 10
            te, err, _, _ = im.tool_errors(nominal, tr, t, Q, stride=stride, site='tip')
            ph = (te >= seg[0] - 1e-9) & (te <= seg[1] + 1e-9)
            peak = np.max(np.abs(U).max(0) / im.TAU_MAX)
            sat = bool(np.any(np.abs(U).max(0) >= 0.999 * im.TAU_MAX))
            rows.append(dict(scenario=sname, trajectory=tr['name'], controller=c,
                             tip_max=float(err.max()), tip_task_max=float(err[ph].max()),
                             tip_task_rms=float(np.sqrt(np.mean(err[ph] ** 2))),
                             final=float(err[-1]), peak=float(peak), saturated=sat))
            print(f"{sname:30s} {tr['name']:17s} {c}: tip max {err.max():8.3f}  on task max {err[ph].max():8.3f} "
                  f"rms {np.sqrt(np.mean(err[ph]**2)):7.3f}  final {err[-1]:7.3f} mm  peak {100*peak:5.1f}%{' SAT' if sat else ''}  ({time.time()-t0:.0f}s)", flush=True)

json.dump(rows, open(OUT, 'w'), indent=1)
print('saved', OUT)
