"""verify_mujoco.py -- check the whole MuJoCo part of the project in one go.

    python verify_mujoco.py          about 4 min (8-10 min on a slow PC)
    python verify_mujoco.py --full   adds the two robustness sweeps, ~12 more min

Every script runs in a temporary copy of this folder, so nothing here is
overwritten or littered. Each result is compared with the result saved in
results/ (the numbers in the report). Prints PASS/FAIL lines like
verify_ros2.sh and saves the same text to check_mujoco.txt.
"""
import glob, json, os, platform, re, shutil, subprocess, sys, tempfile, time

HERE = os.path.dirname(os.path.abspath(__file__))
LOG = []
NPASS = NFAIL = 0


def say(s=''):
    print(s, flush=True)
    LOG.append(s)


def ok(s):
    global NPASS
    NPASS += 1
    say('   PASS  ' + s)


def no(s):
    global NFAIL
    NFAIL += 1
    say('   FAIL  ' + s)


def hdr(s):
    say('')
    say('---- ' + s + ' ----')


def flat(d, p=''):
    if isinstance(d, dict):
        for k, v in d.items():
            yield from flat(v, f'{p}/{k}')
    elif isinstance(d, list):
        for i, v in enumerate(d):
            yield from flat(v, f'{p}[{i}]')
    else:
        yield p, d


def compare(saved, new, skip=('time', 'wall', 'sec', 'elapsed')):
    """Worst relative difference over the numbers both files share."""
    a, b = dict(flat(saved)), dict(flat(new))
    worst, where, n = 0.0, '', 0
    for k, v in a.items():
        if any(s in k.lower() for s in skip):
            continue
        w = b.get(k)
        if isinstance(v, bool) or isinstance(w, bool):
            continue
        if isinstance(v, (int, float)) and isinstance(w, (int, float)):
            n += 1
            d = abs(v - w) / max(abs(v), 1e-3)
            if d > worst:
                worst, where = d, k
    return worst, where, n


def run(work, args, timeout=1800):
    t = time.time()
    r = subprocess.run([sys.executable] + args, cwd=work, capture_output=True, text=True,
                       timeout=timeout, env=dict(os.environ, MPLBACKEND='Agg'))
    return r.returncode, r.stdout + r.stderr, time.time() - t


def check_json(work, script, args, jname, label, tol=0.01):
    saved_path = os.path.join(HERE, 'results', jname)
    if not os.path.exists(saved_path):
        no(f'{label}: saved results/{jname} missing')
        return
    saved = json.load(open(saved_path))
    rc, out, dt = run(work, [script] + args)
    newp = os.path.join(work, 'results', jname)
    if rc != 0 or not os.path.exists(newp):
        no(f'{label}: {script} failed (exit {rc})')
        say('        ' + '\n        '.join(out.strip().splitlines()[-4:]))
        return
    worst, where, n = compare(saved, json.load(open(newp)))
    if n == 0:
        no(f'{label}: no numbers to compare')
    elif worst <= tol:
        ok(f'{label}: {n} numbers reproduce the report (worst difference {100 * worst:.3f} %, {dt:.0f} s)')
    else:
        no(f'{label}: differs by {100 * worst:.2f} % at {where}')


def main():
    full = '--full' in sys.argv
    say('=' * 63)
    say(' MuJoCo verification')
    say(f" {time.strftime('%Y-%m-%d %H:%M')}   {platform.system()} {platform.release()}, Python {platform.python_version()}")
    say('=' * 63)

    hdr('1. environment')
    for mod in ('mujoco', 'numpy', 'scipy', 'matplotlib'):
        try:
            m = __import__(mod)
            ok(f'{mod} {m.__version__}')
        except Exception as e:  # noqa: BLE001
            no(f'{mod} missing -- pip install {mod}  ({e.__class__.__name__})')
    if NFAIL:
        return finish()

    import mujoco
    import numpy as np

    hdr('2. the model')
    m = mujoco.MjModel.from_xml_path(os.path.join(HERE, 'iiwa_cad.xml'))
    njnt = sum(1 for i in range(m.njnt) if m.jnt_type[i] == mujoco.mjtJoint.mjJNT_HINGE)
    (ok if njnt == 7 else no)(f'iiwa_cad.xml loads: {m.nbody - 1} bodies, {njnt} hinge joints, {m.nmesh} meshes')
    mass = float(m.body_mass[1:].sum())
    (ok if abs(mass - 18.29) < 0.1 else no)(f'moving mass {mass:.2f} kg (7 links + torch; the URDF gives 18.29 kg)')
    d = mujoco.MjData(m)
    mujoco.mj_step(m, d)
    (ok if np.all(np.isfinite(d.qpos)) else no)('one physics step runs')

    work = tempfile.mkdtemp(prefix='iiwa_mj_')
    try:
        for f in os.listdir(HERE):
            src = os.path.join(HERE, f)
            if f in ('results', '__pycache__') or f.endswith(('.npy', '.mp4', '.txt')):
                continue
            (shutil.copytree if os.path.isdir(src) else shutil.copy2)(src, os.path.join(work, f))
        os.makedirs(os.path.join(work, 'results'), exist_ok=True)

        hdr('3. MuJoCo model against the exact Simscape (MATLAB) model')
        rc, out, _ = run(work, ['validate_mjcf.py'])
        tool = re.search(r'tool point\s+max\s+([\d.eE+-]+)', out)
        mm = re.search(r'mass matrix\s+max\s+([\d.eE+-]+)', out)
        g = re.search(r'gravity\s+max\s+([\d.eE+-]+)', out)
        if rc == 0 and tool and mm and g:
            (ok if float(tool.group(1)) < 1e-3 else no)(f'tool point agrees to {float(tool.group(1)):.1e} mm')
            (ok if float(mm.group(1)) < 1e-6 else no)(f'mass matrix agrees to {float(mm.group(1)):.1e} kg m^2')
            (ok if float(g.group(1)) < 1e-5 else no)(f'gravity torques agree to {float(g.group(1)):.1e} N m')
        else:
            no('validate_mjcf.py did not run')
            say('        ' + '\n        '.join(out.strip().splitlines()[-4:]))

        hdr('4. URDF (ROS 2) dynamics against the CAD model')
        rc, out, _ = run(work, ['validate_urdf.py'])
        mr = re.search(r'mass matrix.*relative max\s+([\d.]+)', out)
        gr = re.search(r'gravity.*relative max\s+([\d.]+)', out)
        if rc == 0 and mr and gr:
            (ok if float(mr.group(1)) < 1.0 else no)(f'M(q) within {mr.group(1)} % (limit 1 %)')
            (ok if float(gr.group(1)) < 2.0 else no)(f'g(q) within {gr.group(1)} % (limit 2 %)')
        else:
            no('validate_urdf.py did not run')

        hdr('5. the controller study: IJC, PDG, CTC on the three tasks (Chapter 10)')
        check_json(work, 'run_study.py', [], 'study_results.json', 'run_study.py')

        hdr('6. contact, observer, ROS-loop emulation')
        check_json(work, 'run_contact.py', [], 'contact_results.json', 'touch sensing (run_contact.py)')
        check_json(work, 'observer_floor.py', [], 'observer_floor.json', 'observer noise floor')
        check_json(work, 'ros_loop_emulator.py', [], 'ros_loop_emulation.json', 'ROS loop emulation')

        hdr('7. the nine control laws of the slides, torque level (Section 9.11)')
        check_json(work, 'run_control_laws.py', [], 'control_laws.json', 'run_control_laws.py', tol=0.05)
        try:
            cl = json.load(open(os.path.join(work, 'results', 'control_laws.json')))
            say('        ' + '  '.join(f"{k} {v['mean']:.2f}" for k, v in cl.items() if 'mean' in v) + '  (mean mm)')
        except Exception:  # noqa: BLE001
            pass

        if full:
            hdr('8. robustness sweeps (--full)')
            check_json(work, 'run_robust.py', [], 'robust_results.json', 'model-error sweep')
            check_json(work, 'run_robust.py', ['PDG_I,CTC_I', 'results/robust_integral.json'],
                       'robust_integral.json', 'model-error sweep with integral')
        else:
            hdr('8. robustness sweeps')
            say('   SKIP  add --full to run them (about 12 more minutes)')
    finally:
        shutil.rmtree(work, ignore_errors=True)
    finish()


def finish():
    say('')
    say('=' * 63)
    say(f'  {NPASS} passed, {NFAIL} failed')
    say('  MuJoCo side is fully working.' if NFAIL == 0 else '  See the FAIL lines above.')
    say('=' * 63)
    try:
        open(os.path.join(HERE, 'check_mujoco.txt'), 'w', encoding='utf-8').write('\n'.join(LOG) + '\n')
    except OSError:
        pass
    sys.exit(1 if NFAIL else 0)


if __name__ == '__main__':
    main()
