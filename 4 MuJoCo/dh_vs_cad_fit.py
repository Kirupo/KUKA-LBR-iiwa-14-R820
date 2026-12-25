import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.chdir(HERE)
# replicate kinematics_report.m section 5 exactly, on the exact CAD reconstruction
import sys, itertools; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from smimodel import SimscapeIiwa
from dh import dh_frames
np.set_printoptions(precision=4, suppress=True, linewidth=170)
r = SimscapeIiwa(); q0 = r.q_asm[:7]
rng = np.random.default_rng(3); K = 40
Q = q0 + (2*rng.random((K,7))-1)*np.deg2rad(60)
AX = np.array([[z for _, z in r.joint_axes(q)] for q in Q])        # K,7,3
PC = np.array([r.frames(q)[8][:3,3] for q in Q])                    # welder body origin
def Rzd(a):
    c, s = np.cos(np.radians(a)), np.sin(np.radians(a)); return np.array([[c,-s,0],[s,c,0],[0,0,1]])
best = (np.inf, None, None)
for ir in range(4):
    Rb = Rzd(90*ir)
    for code in range(128):
        s = np.array([1-2*((code>>i)&1) for i in range(7)], float)
        err = 0
        for k in range(10):
            T = dh_frames(s*Q[k])
            for i in range(7): err += 1 - s[i]*(AX[k,i] @ (Rb @ T[i][:3,2]))
        if err < best[0]: best = (err, s, ir*90)
err, sB, rot = best
print('best sign map s =', sB.astype(int), '  base rotation', rot, 'deg   cost', round(err,6))
Rb = Rzd(rot)
A = np.zeros((3*K,6)); b = np.zeros(3*K); ang = 0
for k in range(K):
    T = dh_frames(sB*Q[k]); p7, R7 = T[7][:3,3], T[7][:3,:3]
    A[3*k:3*k+3] = np.hstack([np.eye(3), Rb@R7]); b[3*k:3*k+3] = PC[k] - Rb@p7
    for i in range(7):
        ang = max(ang, np.degrees(np.arccos(np.clip(sB[i]*(AX[k,i] @ (Rb@T[i][:3,2])), -1, 1))))
x, *_ = np.linalg.lstsq(A, b, rcond=None)
res = (A@x - b).reshape(K,3); e = np.linalg.norm(res, axis=1)*1000
print(f'axes agree within {ang:.4f} deg | tool residual max {e.max():.4f} mm mean {e.mean():.4f} mm')
print('fitted base offset', np.round(x[:3]*1000,1), 'mm | tool offset in flange frame', np.round(x[3:]*1000,1), 'mm')
print('\n(MATLAB printed: axes 0.6330 deg, max 5.3312, mean 2.3671, base [61.0 120.0 54.6], tool [0.2 0.8 -35.0])')
