#!/usr/bin/env python3
"""Rebuild kuka_iiwa14.urdf with a correct kinematic chain.

The URDF that make_urdf2.m produced places its joint axes away from the real
hinges -- 55 mm out at joint 2, 243 mm out at joint 7 -- because of how the
Simscape JointToParentTransform / ChildToJointTransform pair was composed. The
meshes still land correctly at one pose, so the arm looks right until a joint
moves; then the links pivot about the wrong points and come apart.

This rebuilds the chain from the project's own validated D-H table instead:

    a_i    = 0 for every link (all axes intersect)
    alpha  = -90, +90, +90, -90, -90, +90, 0 degrees
    d      = 360, 0, 420, 0, 400, 0, 126 mm

The STL files are authored in assembly coordinates, and their z extents match
that table exactly -- link_7.stl tops out at 1306.00 mm, which is
360+420+400+126. So the assembly pose IS the D-H zero pose, and each link's
visual origin is simply the inverse of its link frame at q = 0.

Inertias are carried over from the old URDF, re-expressed in the new frames.

Writes kuka_iiwa14.urdf next to the old one, keeping a backup.
"""
import shutil
import xml.etree.ElementTree as ET

import numpy as np

SRC = 'kuka_iiwa14.urdf'
OUT = 'kuka_iiwa14.urdf'
BAK = 'kuka_iiwa14.urdf.bak_chain'

PKG = 'kuka_iiwa14_description'
MESH = ['link_1.stl', 'link_2.stl', 'link_3.stl', 'link_4.stl',
        'link_5.stl', 'link_6.stl', 'link_7.stl', 'Welder.stl']

# the project's D-H table (metres, radians)
ALPHA = np.deg2rad([-90.0, 90.0, 90.0, -90.0, -90.0, 90.0, 0.0])
D = np.array([0.360, 0.0, 0.420, 0.0, 0.400, 0.0, 0.126])
A = np.zeros(7)

EFFORT = [320, 320, 176, 176, 110, 40, 40]
LIMIT = np.deg2rad([170, 120, 170, 120, 170, 120, 175])
VEL = 2.0

LINKS = ['Base', 'Body1', 'Body2', 'Body3', 'Body4',
         'Body5', 'Body6', 'Body7', 'Body8']


# ---------------------------------------------------------------- helpers
def rpy_to_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = (np.cos(r), np.sin(r), np.cos(p),
                              np.sin(p), np.cos(y), np.sin(y))
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp,     cp * sr,                cp * cr]])


def matrix_to_rpy(R):
    """Inverse of rpy_to_matrix, for the URDF's fixed-axis convention."""
    sp = -R[2, 0]
    sp = min(max(sp, -1.0), 1.0)
    p = np.arcsin(sp)
    if abs(abs(sp) - 1.0) < 1e-9:          # gimbal lock
        y = 0.0
        r = np.arctan2(-R[1, 2], R[1, 1])
    else:
        y = np.arctan2(R[1, 0], R[0, 0])
        r = np.arctan2(R[2, 1], R[2, 2])
    return r, p, y


def T(R, p):
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = p
    return M


def dh_joint_origin(i):
    """Parent-link frame -> joint i frame, for standard D-H.

    A_i = Rz(theta) Tz(d) Tx(a) Rx(alpha). The theta part is the joint
    variable, so the fixed part that precedes it, as seen from the previous
    link frame, is Tz(d_{i-1}) Tx(a_{i-1}) Rx(alpha_{i-1}) -- which is why
    joint i carries link i-1's d, a and alpha.
    """
    if i == 0:
        return np.eye(4)
    j = i - 1
    M = T(np.eye(3), np.array([0.0, 0.0, D[j]]))
    M = M @ T(np.eye(3), np.array([A[j], 0.0, 0.0]))
    ca, sa = np.cos(ALPHA[j]), np.sin(ALPHA[j])
    M = M @ T(np.array([[1, 0, 0], [0, ca, -sa], [0, sa, ca]]), np.zeros(3))
    return M


def chain_frames(q):
    """World pose of each link frame at joint vector q. frames[0] is Base."""
    out = [np.eye(4)]
    M = np.eye(4)
    for i in range(7):
        M = M @ dh_joint_origin(i)
        c, s = np.cos(q[i]), np.sin(q[i])
        M = M @ T(np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]), np.zeros(3))
        out.append(M.copy())
    # the fixed tool joint: translate along z by d7 to the flange
    out.append(out[-1] @ T(np.eye(3), np.array([0.0, 0.0, D[6]])))
    return out


def fmt(v):
    return ' '.join('%.6f' % x for x in v)


# ---------------------------------------------------------------- read old
old_root = ET.parse(SRC).getroot()

old_inertial = {}
for l in old_root.findall('link'):
    inert = l.find('inertial')
    if inert is None:
        continue
    o = inert.find('origin')
    xyz = np.array([float(x) for x in o.get('xyz').split()])
    m = float(inert.find('mass').get('value'))
    a = inert.find('inertia').attrib
    I = np.array([[float(a['ixx']), float(a['ixy']), float(a['ixz'])],
                  [float(a['ixy']), float(a['iyy']), float(a['iyz'])],
                  [float(a['ixz']), float(a['iyz']), float(a['izz'])]])
    old_inertial[l.get('name')] = (xyz, m, I)

old_visual = {}
for l in old_root.findall('link'):
    v = l.find('visual')
    o = v.find('origin') if v is not None else None
    if o is None:
        old_visual[l.get('name')] = np.eye(4)
        continue
    xyz = np.array([float(x) for x in o.get('xyz').split()])
    rpy = [float(x) for x in o.get('rpy').split()]
    old_visual[l.get('name')] = T(rpy_to_matrix(*rpy), xyz)

# old link frames, at the pose where its visuals are exact (solved separately)
Q_OLD = np.deg2rad([-10.5664, -6.1711, -17.9997, -27.0111, 12.8544,
                    -0.3722, 7.8585])


def old_chain_frames(q):
    """Replay the old URDF's chain so inertias can be moved across."""
    frames = [np.eye(4)]
    M = np.eye(4)
    for j in old_root.findall('joint'):
        o = j.find('origin')
        xyz = np.array([float(x) for x in o.get('xyz').split()])
        rpy = [float(x) for x in o.get('rpy').split()]
        M = M @ T(rpy_to_matrix(*rpy), xyz)
        if j.get('type') == 'revolute':
            k = len(frames) - 1
            c, s = np.cos(q[k]), np.sin(q[k])
            M = M @ T(np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]), np.zeros(3))
        frames.append(M.copy())
    return frames


# ---------------------------------------------------------------- build new
new_frames = chain_frames(np.zeros(7))
old_frames = old_chain_frames(Q_OLD)

lines = ['<?xml version="1.0"?>',
         '<robot name="kuka_iiwa14">',
         '  <material name="grey"><color rgba="0.78 0.80 0.84 1"/></material>']

for idx, name in enumerate(LINKS):
    lines.append('  <link name="%s">' % name)

    # ---- inertial, re-expressed in the new link frame ----
    if name in old_inertial:
        xyz_old, mass, I_old = old_inertial[name]
        # old link frame -> assembly coords -> new link frame
        X = np.linalg.inv(new_frames[idx]) @ old_frames[idx]
        com = (X @ np.append(xyz_old, 1.0))[:3]
        R = X[:3, :3]
        I_new = R @ I_old @ R.T
        lines.append('    <inertial>')
        lines.append('      <origin xyz="%s" rpy="0 0 0"/>' % fmt(com))
        lines.append('      <mass value="%.6f"/>' % mass)
        lines.append('      <inertia ixx="%.8g" ixy="%.8g" ixz="%.8g" '
                     'iyy="%.8g" iyz="%.8g" izz="%.8g"/>'
                     % (I_new[0, 0], I_new[0, 1], I_new[0, 2],
                        I_new[1, 1], I_new[1, 2], I_new[2, 2]))
        lines.append('    </inertial>')

    # ---- visual: the mesh is in assembly coords, which is this chain at q=0 ----
    V = np.linalg.inv(new_frames[idx])
    if name == 'Base':
        mesh = 'base.stl'
    else:
        mesh = MESH[idx - 1]
    if name == 'Body8':
        # The welder STL is authored in its own local frame, not assembly
        # coordinates: it runs from y=0 to y=123 mm. Turn it so it points
        # along the tool's own z axis, outward from the flange.
        V = T(rpy_to_matrix(np.pi / 2, 0.0, 0.0), np.zeros(3))
    r, p, y = matrix_to_rpy(V[:3, :3])
    lines.append('    <visual>')
    lines.append('      <origin xyz="%s" rpy="%s"/>' % (fmt(V[:3, 3]), fmt([r, p, y])))
    lines.append('      <geometry><mesh filename="package://%s/meshes/%s" '
                 'scale="0.001 0.001 0.001"/></geometry>' % (PKG, mesh))
    lines.append('      <material name="grey"/>')
    lines.append('    </visual>')
    lines.append('  </link>')

    # ---- joint leading to the next link ----
    if idx < 7:
        O = dh_joint_origin(idx)
        r, p, y = matrix_to_rpy(O[:3, :3])
        lines.append('  <joint name="Joint%d" type="revolute">' % (idx + 1))
        lines.append('    <parent link="%s"/>' % name)
        lines.append('    <child link="%s"/>' % LINKS[idx + 1])
        lines.append('    <origin xyz="%s" rpy="%s"/>' % (fmt(O[:3, 3]), fmt([r, p, y])))
        lines.append('    <axis xyz="0 0 1"/>')
        lines.append('    <limit lower="%.6f" upper="%.6f" effort="%g" velocity="%g"/>'
                     % (-LIMIT[idx], LIMIT[idx], EFFORT[idx], VEL))
        lines.append('  </joint>')
    elif idx == 7:
        lines.append('  <joint name="Joint8" type="fixed">')
        lines.append('    <parent link="Body7"/>')
        lines.append('    <child link="Body8"/>')
        lines.append('    <origin xyz="0.000000 0.000000 %.6f" rpy="0 0 0"/>' % D[6])
        lines.append('  </joint>')

lines.append('</robot>')

shutil.copyfile(SRC, BAK)
open(OUT, 'w').write('\n'.join(lines) + '\n')
print('wrote %s  (backup: %s)' % (OUT, BAK))
