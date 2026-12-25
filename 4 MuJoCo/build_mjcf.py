"""Build a MuJoCo MJCF model of the iiwa directly from the CAD export.

This is NOT the D-H/URDF model. Every joint frame, mass, centre of mass and
inertia tensor comes straight from AssemMain_DataFile.m, with the same joint
senses as the Simscape model, so the joint angles are the MATLAB angles.

Construction: for the joint between parent P and child C, Simscape gives the
base frame B (in P) and follower frame F (in C) and T_C = T_P B Rz(q) F^-1.
In MuJoCo the child body is placed at B F^-1 relative to its parent, and its
hinge sits at F's origin along F's z axis, because
    B Rz(q) F^-1 = (B F^-1) (F Rz(q) F^-1)
and F Rz(q) F^-1 is a rotation by q about that axis in the child frame.

Usage: python3 build_mjcf.py [out.xml] [--collision]
"""
import sys
import numpy as np
sys.path.insert(0, '.')
from smimodel import SimscapeIiwa

TAU_MAX = [320, 320, 176, 176, 110, 40, 40]
MESH = {'base': 'base', 'link 1': 'link_1', 'link 2': 'link_2', 'link 3': 'link_3',
        'link 4': 'link_4', 'link 5': 'link_5', 'link 6': 'link_6', 'link 7': 'link_7',
        'Welder': 'Welder'}


def quat_from_R(R):
    q = np.empty(4)
    t = np.trace(R)
    if t > 0:
        s = 0.5 / np.sqrt(t + 1.0)
        q[:] = [0.25 / s, (R[2, 1] - R[1, 2]) * s, (R[0, 2] - R[2, 0]) * s, (R[1, 0] - R[0, 1]) * s]
    else:
        i = np.argmax(np.diag(R))
        if i == 0:
            s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
            q[:] = [(R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s]
        elif i == 1:
            s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
            q[:] = [(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s]
        else:
            s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
            q[:] = [(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s]
    return q / np.linalg.norm(q)


def f(v, p=9):
    return ' '.join(f'{x:.{p}g}' for x in np.atleast_1d(v))


def build(collision=False, plate=None, friction=None, damping=None, mass_scale=None, payload=0.0, solref='0.02 1'):
    """Return MJCF text.
    plate      : dict(pos=[x,y,z], size=[hx,hy,hz]) adds a work plate and a torch-tip sphere
    friction   : list of 7 joint Coulomb friction torques (N m), MuJoCo frictionloss
    damping    : list of 7 viscous coefficients (N m s/rad)
    mass_scale : list of 9 multipliers on mass and inertia, to build a deliberately wrong model
    """
    SOLREF = solref
    r = SimscapeIiwa()
    fr = friction or [0] * 7
    dp = damping or [0] * 7
    ms = mass_scale or [1] * 9
    xml = ['<mujoco model="kuka_iiwa14_cad">',
           '  <compiler angle="radian" meshdir="meshes" autolimits="true"/>',
           '  <option gravity="0 0 -9.80665" timestep="0.0005" integrator="implicitfast"/>',
           '  <visual><global offwidth="1280" offheight="960"/><quality shadowsize="4096"/></visual>',
           '  <asset>']
    for part, fn in MESH.items():
        xml.append(f'    <mesh name="{fn}" file="{fn}.stl" scale="0.001 0.001 0.001"/>')
    xml += ['    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.94 0.95 0.97" rgb2="0.70 0.74 0.80" width="512" height="512"/>',
            '    <texture name="grid" type="2d" builtin="checker" rgb1=".92 .92 .9" rgb2=".84 .84 .82" width="512" height="512"/>',
            '    <material name="floor" texture="grid" texrepeat="8 8"/>',
            '    <material name="arm" rgba="0.86 0.87 0.89 1"/>',
            '    <material name="dark" rgba="0.25 0.27 0.30 1"/>',
            '    <material name="torch" rgba="0.80 0.45 0.15 1"/>',
            '    <material name="steel" rgba="0.55 0.58 0.62 1"/>',
            '  </asset>',
            '  <default>',
            '    <geom contype="0" conaffinity="0"/>',
            '  </default>',
            '  <worldbody>',
            '    <light pos="1.5 -1.5 3" dir="-0.5 0.5 -1" diffuse="0.8 0.8 0.8"/>',
            '    <light pos="-1.5 1 2.5" dir="0.5 -0.3 -1" diffuse="0.35 0.35 0.35"/>',
            '    <geom name="floor" type="plane" size="2 2 0.05" material="floor"/>',
            f'    <geom name="base" type="mesh" mesh="base" material="dark"/>']
    if plate:
        xml.append(f'    <geom name="plate" type="box" pos="{f(plate["pos"])}" quat="{f(plate.get("quat", [1, 0, 0, 0]))}" size="{f(plate["size"])}" '
                   f'material="steel" contype="1" conaffinity="1" friction="0.3 0.005 0.0001" '
                   f'solref="{SOLREF}" solimp="0.95 0.99 0.001"/>')

    indent = '    '
    for k in range(8):
        b = r.body[k + 1]
        X = r.B[k] @ np.linalg.inv(r.F[k])            # child relative to parent at q = 0
        if k == 7:                                     # welder: weld at its assembly angle
            from smimodel import Rz
            X = r.B[k] @ Rz(r.q_asm[7]) @ np.linalg.inv(r.F[k])
        xml.append(f'{indent}<body name="{b["part"].replace(" ", "")}" pos="{f(X[:3, 3])}" quat="{f(quat_from_R(X[:3, :3]))}">')
        indent += '  '
        I = b['I'] * ms[k + 1]
        xml.append(f'{indent}<inertial pos="{f(b["com"])}" mass="{b["m"] * ms[k + 1]:.9g}" '
                   f'fullinertia="{f([I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]])}"/>')
        if k < 7:
            Fk = r.F[k]
            xml.append(f'{indent}<joint name="A{k + 1}" type="hinge" pos="{f(Fk[:3, 3])}" axis="{f(Fk[:3, 2])}" '
                       f'damping="{dp[k]}" frictionloss="{fr[k]}" armature="0"/>')
        mat = 'torch' if k == 7 else ('dark' if k in (1, 3, 5) else 'arm')
        xml.append(f'{indent}<geom type="mesh" mesh="{MESH[b["part"]]}" material="{mat}"/>')
        if k == 7:
            # torch tip in the welder frame: the far end of the nozzle along +y
            # three reference points on the tool, all in the welder frame:
            #   ee_matlab : the weld-joint frame importrobot uses as the end effector (35 mm inside link 7)
            #   tcp       : the flange face, = D-H frame 7 (d7 = 126 mm)
            #   tip       : the end of the bent torch nozzle, from the welder mesh
            xml.append(f'{indent}<site name="ee_matlab" pos="0 -0.035 0" size="0.004" rgba="0 0 1 1"/>')
            xml.append(f'{indent}<site name="tcp" pos="0 0 0" size="0.004" rgba="1 0 0 1"/>')
            xml.append(f'{indent}<site name="tip" pos="-0.01406 0.12285 0" size="0.003" rgba="0 1 0 1"/>')
            if payload > 0:
                xml.append(f'{indent}<body name="payload" pos="0 0.06 0">')
                xml.append(f'{indent}  <inertial pos="0 0 0" mass="{payload:.6g}" diaginertia="{f([payload*4e-4]*3)}"/>')
                xml.append(f'{indent}  <geom type="sphere" size="0.03" rgba="0.2 0.4 0.9 0.6"/>')
                xml.append(f'{indent}</body>')
            if plate:
                xml.append(f'{indent}<geom name="tipball" type="sphere" pos="-0.01406 0.12285 0" size="0.003" '
                           f'contype="1" conaffinity="1" friction="0.3 0.005 0.0001" rgba="1 .2 .1 1" '
                           f'solref="{SOLREF}" solimp="0.95 0.99 0.001"/>')
    for k in range(8):
        indent = indent[:-2]
        xml.append(f'{indent}</body>')
    xml += ['  </worldbody>', '  <actuator>']
    for k in range(7):
        xml.append(f'    <motor name="m{k + 1}" joint="A{k + 1}" gear="1" ctrlrange="{-TAU_MAX[k]} {TAU_MAX[k]}"/>')
    xml += ['  </actuator>', '</mujoco>']
    return '\n'.join(xml)


if __name__ == '__main__':
    out = sys.argv[1] if len(sys.argv) > 1 else 'iiwa_cad.xml'
    open(out, 'w').write(build())
    print('written', out)
