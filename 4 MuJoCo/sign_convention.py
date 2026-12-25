import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.chdir(HERE)
import sys; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from smimodel import SimscapeIiwa
from dh import dh_axes, dh_tool, dh_frames
np.set_printoptions(precision=4, suppress=True, linewidth=170)
r = SimscapeIiwa()
print('joint axis directions at q = 0:')
s = []
for k, ((od, zd), (os_, zs)) in enumerate(zip(dh_axes(np.zeros(7)), r.joint_axes(np.zeros(7)))):
    dot = zd @ zs
    s.append(np.sign(dot))
    print(f'  A{k+1}:  D-H {np.round(zd,3)}   CAD {np.round(zs,3)}   dot {dot:+.4f}   angle between lines {np.degrees(np.arccos(min(1,abs(dot)))):.3f} deg')
s = np.array(s)
print('\nsign map  q_CAD = s * q_DH  with s =', s.astype(int))

# test both hypotheses on random poses
rng = np.random.default_rng(1)
q0 = r.q_asm[:7]
def welder_tip(qc):
    # torch tip: find the welder point that matches D-H tool at q=0 later; for now use welder origin
    return r.tool_point(qc)
for label, smap in [('same angles (s = +1)', np.ones(7)), ('with sign map', s)]:
    P_dh, P_cad = [], []
    for _ in range(40):
        q = q0 + np.deg2rad(rng.uniform(-60, 60, 7))
        P_dh.append(dh_tool(q)); P_cad.append(welder_tip(smap * q))
    P_dh, P_cad = np.array(P_dh), np.array(P_cad)
    # best constant offset in world (base) — the kind Section 2.6 fitted
    off = (P_cad - P_dh).mean(0)
    err = np.linalg.norm(P_cad - P_dh - off, axis=1)
    print(f'\n{label}: after a constant offset {np.round(off*1000,1)} mm, tool error max {err.max()*1000:.1f} mm, mean {err.mean()*1000:.1f} mm')
