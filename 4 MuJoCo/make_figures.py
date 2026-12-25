import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.chdir(HERE)
import sys, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

INK, INK2, GRID, AXIS = '#191919', '#666666', '#e7e7e7', '#c2c2c2'
C = {'IJC': '#257de0', 'PDG': '#f47230', 'CTC': '#00b894', 'CTC_I': '#f2a600'}
LBL = {'IJC': 'IJC (independent PID)', 'PDG': 'PDG (PD + gravity)', 'CTC': 'CTC (computed torque)',
       'CTC_I': 'CTC + integral'}
plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 9, 'axes.edgecolor': AXIS, 'axes.labelcolor': INK2,
                     'xtick.color': INK2, 'ytick.color': INK2, 'axes.grid': True, 'grid.color': GRID,
                     'grid.linewidth': 0.6, 'axes.spines.top': False, 'axes.spines.right': False,
                     'legend.frameon': False, 'axes.titlesize': 10, 'axes.titlecolor': INK})
OUT = 'results/figures/'
os.makedirs(OUT, exist_ok=True)

# ---------------------------------------------------------------- F1: error at three points
logs = np.load('study_logs.npy', allow_pickle=True).item()
import iiwa_mujoco as im
im.load_gains('gains.mat')
P = im.Plant(timestep=2e-4)
trajs = np.load('study_trajs.npy', allow_pickle=True)
trB = trajs[1]
L = logs['IJC|B_cartesian_line']
fig, ax = plt.subplots(figsize=(7.2, 2.9))
cols = ['#257de0', '#f47230', '#00b894']
for (site, name), col in zip([('ee_matlab', 'MATLAB end-effector frame (35 mm inside link 7)'),
                              ('tcp', 'flange face (D–H frame 7)'), ('tip', 'torch nozzle tip')], cols):
    te, err, _, _ = im.tool_errors(P, trB, L['t'], L['Q'], stride=10, site=site)
    seam = (te >= 2.5) & (te <= 4.5)
    ax.plot(te, err, color=col, lw=2, label=f'{name}: peak {err.max():.1f} mm, on seam {err[seam].max():.1f} mm')
ax.axvspan(2.5, 4.5, color='#efefef', zorder=0, lw=0)
ax.text(3.5, 22, 'on the seam\n(2.5–4.5 s)', ha='center', color=INK2, fontsize=8)
ax.set_xlabel('time (s)'); ax.set_ylabel('position error (mm)')
ax.set_title('Trajectory B with IJC: the same joint motion, measured at three points on the tool', loc='left')
ax.legend(loc='upper right', fontsize=7.5)
ax.set_ylim(0, 75)
fig.tight_layout(); fig.savefig(OUT + 'mj_three_points.png', dpi=220); plt.close(fig)

# ---------------------------------------------------------------- F2: robustness dot plot
R = json.load(open('results/robust_results.json')) + json.load(open('results/robust_integral.json'))
scen = ['nominal', 'links 26 % heavier', '2 kg unmodelled payload', 'joint friction',
        'all three (heavier+2kg+fric)', '5 kg unmodelled payload']
names = ['exact model', 'links 26 % heavier', '2 kg payload', 'joint friction', 'all three combined',
         '5 kg payload']
ctrls = ['IJC', 'PDG', 'CTC', 'CTC_I']
fig, axes = plt.subplots(1, 2, figsize=(7.4, 3.8), sharey=True, layout='constrained')
for ax, tname, title in zip(axes, ['B_cartesian_line', 'star'], ['Weld line (on the seam)', 'Star (while drawing)']):
    for i, c in enumerate(ctrls):
        y = np.arange(len(scen)) + (i - 1.5) * 0.17
        x = [next(r['tip_task_max'] for r in R if r['scenario'] == s and r['controller'] == c and r['trajectory'] == tname)
             for s in scen]
        x = np.maximum(x, 2e-4)
        ax.scatter(x, y, s=34, color=C[c], edgecolor='white', linewidth=1, zorder=3, label=LBL[c])
    ax.set_xscale('log'); ax.set_xlim(1e-4, 1000)
    ax.set_xticks([1e-3, 1e-1, 1e1, 1e3]); ax.set_xticklabels(['0.001', '0.1', '10', '1000'])
    ax.set_title(title, loc='left'); ax.set_xlabel('max torch-tip error (mm, log)')
    ax.grid(axis='y', visible=False)
    for v in (1, 10, 100):
        ax.axvline(v, color=GRID, lw=0.6, zorder=0)
axes[0].set_yticks(range(len(scen))); axes[0].set_yticklabels(names); axes[0].invert_yaxis()
fig.legend(*axes[0].get_legend_handles_labels(), loc='outside lower center', ncol=4, fontsize=8, handletextpad=0.3, columnspacing=1.2)
fig.suptitle('Controllers designed on the nominal model, run on a robot that differs from it', x=0.02, ha='left', color=INK, fontsize=10)
fig.savefig(OUT + 'mj_robustness.png', dpi=220); plt.close(fig)

# ---------------------------------------------------------------- F3: contact detection
cr = json.load(open('results/contact_results.json'))
n = np.array(cr['geometry']['n'])
fig, axes = plt.subplots(2, 1, figsize=(7.2, 4.2), sharex=True)
for key, fname, ls in [('no reaction', 'contact_noreact.npy', '-'), ('stop on detection', 'contact_react.npy', '-')]:
    L = np.load(fname, allow_pickle=True).item()
    t = L['t']; s = (t > 4.4) & (t < 6.0)
    Fn = -(L['F'] @ n); Fh = -(L['Fhat'] @ n)
    ax = axes[0] if key == 'no reaction' else axes[1]
    ax.plot(t[s], Fn[s], color='#257de0', lw=2, label='true contact force (MuJoCo)')
    ax.plot(t[s], Fh[s], color='#f47230', lw=2, ls='--', label='estimated by the momentum observer')
    td = cr[key]['t_detect']
    ax.axvline(td, color=INK2, lw=1, ls=':')
    ax.text(td + 0.03, ax.get_ylim()[1] * 0.85 if ax.get_ylim()[1] > 1 else 20, f'detected {1000*(td-cr[key]["t_contact"]):.1f} ms after contact',
            color=INK, fontsize=8)
    ax.set_ylabel('force along torch (N)')
    ax.set_title(f'{key.capitalize()}: final force {cr[key]["F_final"]:.1f} N', loc='left')
axes[0].legend(loc='lower right', fontsize=8)
axes[1].set_xlabel('time (s)')
fig.tight_layout(); fig.savefig(OUT + 'mj_contact.png', dpi=220); plt.close(fig)
print('figures written')
