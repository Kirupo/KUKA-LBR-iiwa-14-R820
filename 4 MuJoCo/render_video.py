import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.chdir(HERE)
import os
os.environ['MUJOCO_GL'] = 'egl'
import sys, subprocess
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, mujoco
from PIL import Image, ImageDraw, ImageFont
import iiwa_mujoco as im

W, H, FPS = 720, 540, 30
m = mujoco.MjModel.from_xml_path('iiwa_cad.xml')
logs = np.load('study_logs.npy', allow_pickle=True).item()
trS = np.load('study_trajs.npy', allow_pickle=True)[2]
tip = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, 'tip')
try:
    FONT = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 18)
    FONTS = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 14)
except Exception:
    FONT = FONTS = ImageFont.load_default()


def tip_path(Q):
    d = mujoco.MjData(m); out = []
    for q in Q:
        d.qpos[:] = q; mujoco.mj_kinematics(m, d); out.append(d.site_xpos[tip].copy())
    return np.array(out)


def add_line(scn, pts, rgba, width):
    for a, b in zip(pts[:-1], pts[1:]):
        if scn.ngeom >= scn.maxgeom - 1: return
        g = scn.geoms[scn.ngeom]
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.zeros(9), np.array(rgba, np.float32))
        mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, width, a, b)
        scn.ngeom += 1


def camera(centre):
    cam = mujoco.MjvCamera(); cam.lookat[:] = centre
    cam.distance = 0.95; cam.azimuth = 18; cam.elevation = -12
    return cam


def frames_for(ctrl, label, err_text):
    L = logs[f'{ctrl}|star']
    t, Q = L['t'], L['Q']
    Qr = L['Qr']
    act = tip_path(Q[::5]); cmd = tip_path(Qr[::5]); tt = t[::5]
    draw = tt >= 2.5
    centre = cmd[draw].mean(0) + np.array([0.12, 0, -0.06])
    r = mujoco.Renderer(m, H, W, max_geom=4000)
    cam = camera(centre)
    opt = mujoco.MjvOption()
    d = mujoco.MjData(m)
    out = []
    for ts in np.arange(0, t[-1], 1 / FPS):
        k = int(np.searchsorted(t, ts)); kk = int(np.searchsorted(tt, ts))
        d.qpos[:] = Q[min(k, len(Q) - 1)]; mujoco.mj_forward(m, d)
        r.update_scene(d, cam, opt)
        add_line(r.scene, cmd[draw][::2], [0.1, 0.1, 0.1, 0.55], 0.0012)
        seg = np.where(draw[:kk + 1])[0]
        if len(seg) > 1:
            add_line(r.scene, act[seg][::2], [0.95, 0.35, 0.10, 1], 0.0022)
        img = Image.fromarray(r.render())
        dr = ImageDraw.Draw(img)
        dr.rectangle([0, 0, W, 34], fill=(25, 25, 25))
        dr.text((12, 7), label, fill=(240, 240, 240), font=FONT)
        dr.text((12, H - 26), f't = {ts:4.2f} s', fill=(40, 40, 40), font=FONTS)
        dr.text((W - 12, H - 26), err_text, fill=(40, 40, 40), font=FONTS, anchor='ra')
        out.append(np.array(img))
    return out


import json
R = {(r['controller'], r['trajectory']): r for r in json.load(open('results/study_results.json'))}
A = frames_for('IJC', 'Independent joint PID (IJC)', f"max tip error while drawing {R[('IJC','star')]['tip']['max']:.1f} mm")
B = frames_for('CTC', 'Computed torque (CTC)', f"max tip error while drawing {R[('CTC','star')]['tip']['max']:.3f} mm")
n = min(len(A), len(B))
os.makedirs('render', exist_ok=True)
for i in range(n):
    Image.fromarray(np.hstack([A[i], np.full((H, 6, 3), 255, np.uint8), B[i]])).save(f'render/f{i:04d}.png')
Image.fromarray(np.hstack([A[n - 1], np.full((H, 6, 3), 255, np.uint8), B[n - 1]])).save('results/figures/mj_star_render.png')
subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', str(FPS), '-i', 'render/f%04d.png',
                '-c:v', 'libx264', '-preset', 'veryfast', '-crf', '23', '-pix_fmt', 'yuv420p', 'results/iiwa_star_IJC_vs_CTC.mp4'], check=True)
print('frames', n, '-> iiwa_star_IJC_vs_CTC.mp4')
