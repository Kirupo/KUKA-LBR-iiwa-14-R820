import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.chdir(HERE)
import sys, json; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, mujoco, iiwa_mujoco as im, build_mjcf as bm
im.load_gains('gains.mat')
nominal = im.Plant(timestep=2e-4)
trB = np.load('study_trajs.npy', allow_pickle=True)[1]          # the weld line: free motion, no contact
SCALE = 30/23.77
res = {}
for name, kw in [('exact model', {}), ('links 26 % heavier', dict(mass_scale=[SCALE]*9)),
                 ('2 kg payload', dict(payload=2.0)), ('joint friction', dict(friction=[5,5,3,3,2,1,1], damping=[2,2,1,1,.5,.3,.3]))]:
    pl = im.Plant(xml_text=bm.build(**kw), timestep=2e-4, integrator='implicitfast') if kw else nominal
    m, d = pl.m, pl.d; mujoco.mj_resetData(m, d); d.qpos[:7] = im.Q0; mujoco.mj_forward(m, d)
    dt = m.opt.timestep; M_prev,_ = nominal.model_terms(im.Q0, np.zeros(7)); integ = np.zeros(7); r = np.zeros(7); xC = np.zeros(7)
    rmax = np.zeros(7); WC = im.WC
    for k in range(int(6.0/dt)):
        tk = k*dt; q, w = d.qpos[:7].copy(), d.qvel[:7].copy()
        ref = np.array([np.interp(tk, trB['t'], trB['q'][:,j]) for j in range(7)])
        rd = np.array([np.interp(tk, trB['t'], trB['qd'][:,j]) for j in range(7)])
        rdd = np.array([np.interp(tk, trB['t'], trB['qdd'][:,j]) for j in range(7)])
        M, h = nominal.model_terms(q, w); e = ref - q
        u = np.clip(M @ (rdd + 3*WC*(rd-w) + 3*WC**2*e + WC**3*xC) + h, -im.TAU_MAX, im.TAU_MAX)  # CTC + integral
        Mdot = (M - M_prev)/dt if k else 0*M; M_prev = M
        integ += (u + Mdot @ w - h + r)*dt; r = 50.0*(M @ w - integ)
        if tk > 0.5: rmax = np.maximum(rmax, np.abs(r))
        d.ctrl[:7] = u; mujoco.mj_step(m, d); xC += e*dt
    res[name] = rmax.tolist()
    print(f'{name:20s} free-motion residual per joint (N m): {np.round(rmax,2)}   max {rmax.max():.2f}')
json.dump(res, open('results/observer_floor.json','w'), indent=1)
