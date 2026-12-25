import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.chdir(HERE)
import sys; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, mujoco
from smimodel import SimscapeIiwa
r = SimscapeIiwa(); q0 = r.q_asm[:7]
m = mujoco.MjModel.from_xml_path('iiwa_cad.xml'); d = mujoco.MjData(m)
tcp = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, 'tcp')
rng = np.random.default_rng(11)
eM=[]; eg=[]; ec=[]; ep=[]
for k in range(200):
    q = q0 + np.deg2rad(rng.uniform(-60,60,7)); qd = rng.uniform(-1,1,7)
    d.qpos[:] = q; d.qvel[:] = 0; mujoco.mj_forward(m,d)
    M = np.zeros((7,7)); mujoco.mj_fullM(m,d,M); g = d.qfrc_bias.copy()
    ep.append(np.linalg.norm(d.site_xpos[tcp] - r.tool_point(q)))
    d.qvel[:] = qd; mujoco.mj_forward(m,d); c = d.qfrc_bias.copy() - g
    eM.append(np.abs(M-r.mass_matrix(q)).max()); eg.append(np.abs(g-r.gravity(q)).max()); ec.append(np.abs(c-r.coriolis(q,qd)).max())
print('MJCF from CAD vs exact Simscape reconstruction, 200 random poses:')
print(f'  tool point      max {max(ep)*1000:.2e} mm')
print(f'  mass matrix     max {max(eM):.2e} kg m^2')
print(f'  gravity         max {max(eg):.2e} N m')
print(f'  Coriolis        max {max(ec):.2e} N m   (reconstruction uses finite-difference dM/dq)')
d.qpos[:] = q0; d.qvel[:] = 0; mujoco.mj_forward(m,d)
M = np.zeros((7,7)); mujoco.mj_fullM(m,d,M)
M_MAT=np.array([[0.3653,0.2151,-0.2295,-0.0330,-0.0085,-0.0054,-0.0004],[0.2151,3.6514,-0.2262,1.2713,-0.0243,-0.1037,0],[-0.2295,-0.2262,0.1689,-0.0138,0.0093,0.0067,0.0004],[-0.0330,1.2713,-0.0138,0.6786,-0.0123,-0.0619,0],[-0.0085,-0.0243,0.0093,-0.0123,0.0093,0.0003,0.0005],[-0.0054,-0.1037,0.0067,-0.0619,0.0003,0.0200,0],[-0.0004,0,0.0004,0,0.0005,0,0.0005]])
G_MAT=np.array([0,13.59,-0.3094,9.554,-0.1884,-0.5656,-0.0003299])
print(f'\nvs MATLAB printout at q0: M {np.abs(M-M_MAT).max():.1e} (print rounding 5e-5), g {np.abs(d.qfrc_bias-G_MAT).max():.1e} N m (print rounding)')
print('tcp at q0 (mm):', np.round(d.site_xpos[tcp]*1000,2), ' + RootGround [61.0 120.7 54.7] mm in Simscape world')
