import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.chdir(HERE)
import sys; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, mujoco
from smimodel import SimscapeIiwa
from dh import dh_tool
r = SimscapeIiwa(); q0 = r.q_asm[:7]
S = np.array([1,1,-1,-1,-1,-1,-1.0])
import re
u=open('kuka_iiwa14.urdf').read().replace('package://kuka_iiwa14_description/meshes/','')
u=re.sub(r'(<robot name="kuka_iiwa14">)', r'\1<mujoco><compiler meshdir="meshes" balanceinertia="false" discardvisual="false"/></mujoco>', u, count=1)
m = mujoco.MjModel.from_xml_string(u); m.opt.gravity[:]=[0,0,-9.80665]; d = mujoco.MjData(m)
rng = np.random.default_rng(7)
eM=[]; eg=[]; ec=[]; relM=[]; relg=[]
for k in range(200):
    q = q0 + np.deg2rad(rng.uniform(-60,60,7)); qd = rng.uniform(-1,1,7)
    d.qpos[:] = S*q; d.qvel[:] = 0; mujoco.mj_forward(m,d)
    M = np.zeros((7,7)); mujoco.mj_fullM(m,d,M); g = d.qfrc_bias.copy()
    d.qvel[:] = S*qd; mujoco.mj_forward(m,d); c = d.qfrc_bias.copy() - g
    Mt, gt, ct = np.diag(S)@M@np.diag(S), S*g, S*c
    Mc, gc, cc = r.mass_matrix(q), r.gravity(q), r.coriolis(q,qd)
    eM.append(np.abs(Mt-Mc).max()); eg.append(np.abs(gt-gc).max()); ec.append(np.abs(ct-cc).max())
    relM.append(np.abs(Mt-Mc).max()/np.abs(Mc).max()); relg.append(np.abs(gt-gc).max()/np.abs(gc).max())
f = lambda a: f'max {np.max(a):.4g}  mean {np.mean(a):.4g}'
print('200 random poses (each joint within +-60 deg of q0), qd uniform in +-1 rad/s')
print('  mass matrix |dM|      ', f(eM), 'kg m^2  | relative max', f'{100*np.max(relM):.2f} %')
print('  gravity |dg|          ', f(eg), 'N m     | relative max', f'{100*np.max(relg):.2f} %')
print('  Coriolis |dC qd|      ', f(ec), 'N m')
# where does the residual come from? compare against an idealised CAD (axes exactly on D-H)
