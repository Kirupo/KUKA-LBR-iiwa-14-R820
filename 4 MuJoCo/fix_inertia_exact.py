"""Write the exact CAD inertial data into the URDF link frames.

Why this is needed
------------------
rebuild_urdf.py (3 December) regenerated the joint chain and the visual origins
of kuka_iiwa14.urdf from the D-H table, but moved each <inertial> block with a
transform taken from the previous, faulty chain. Every centre of mass ended up
outside its own link. Nothing in the running ROS 2 system reads those blocks, so
it went unnoticed until the URDF was loaded into a physics engine.

How the exact values are obtained
---------------------------------
AssemMain_DataFile.m (the Simscape Multibody Link export) gives every body's
mass, centre of mass and inertia tensor in that body's reference frame. The
SolidWorks parts were drawn in place with the arm straight up, so at q = 0 the
CAD body frames and the URDF link frames describe the same physical pose; at
that pose a point is moved from one to the other by
    p_urdf = inv(T_urdf_link(0)) @ T_cad_body(0) @ p_cad
and the inertia tensor is rotated the same way. q = 0 is the same pose in both
models even though joints A3..A7 turn in opposite senses (0 = -0).

Usage:  python3 fix_inertia_exact.py  <in.urdf>  <out.urdf>
"""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.chdir(HERE)

import sys
import numpy as np
import xml.etree.ElementTree as ET
sys.path.insert(0, '.')
from smimodel import SimscapeIiwa


def rpy_to_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def urdf_link_frames_at_zero(root):
    """World transform of every link at q = 0, following parent->child joints."""
    frames = {}
    joints = root.findall('joint')
    children = {j.find('child').get('link') for j in joints}
    base = next(l.get('name') for l in root.findall('link') if l.get('name') not in children)
    frames[base] = np.eye(4)
    changed = True
    while changed:
        changed = False
        for j in joints:
            p, c = j.find('parent').get('link'), j.find('child').get('link')
            if p in frames and c not in frames:
                o = j.find('origin')
                T = np.eye(4)
                T[:3, :3] = rpy_to_matrix(*[float(v) for v in o.get('rpy').split()])
                T[:3, 3] = [float(v) for v in o.get('xyz').split()]
                frames[c] = frames[p] @ T
                changed = True
    return frames


def main(src, dst):
    cad = SimscapeIiwa()
    Tcad = cad.frames(np.zeros(7))                  # 9 CAD body frames at q = 0
    tree = ET.parse(src)
    root = tree.getroot()
    Turdf = urdf_link_frames_at_zero(root)

    # URDF link name -> CAD body index (0 = base, 8 = welder)
    link_to_body = {'Body%d' % k: k for k in range(1, 9)}

    print(f"{'link':7s} {'CAD part':8s} {'mass':>7s}   {'CoM in URDF link frame (mm)':>32s}")
    for link in root.findall('link'):
        name = link.get('name')
        if name not in link_to_body:
            continue
        b = cad.body[link_to_body[name]]
        Tc = Tcad[link_to_body[name]]
        Tu = Turdf[name]
        X = np.linalg.inv(Tu) @ Tc                  # CAD body frame -> URDF link frame
        com = X[:3, :3] @ b['com'] + X[:3, 3]
        I = X[:3, :3] @ b['I'] @ X[:3, :3].T

        inr = link.find('inertial')
        if inr is None:
            inr = ET.SubElement(link, 'inertial')
            ET.SubElement(inr, 'origin'); ET.SubElement(inr, 'mass'); ET.SubElement(inr, 'inertia')
        inr.find('origin').set('xyz', ' '.join('%.6f' % v for v in com))
        inr.find('origin').set('rpy', '0 0 0')
        inr.find('mass').set('value', '%.6f' % b['m'])
        ia = inr.find('inertia')
        for key, (i, j) in dict(ixx=(0, 0), ixy=(0, 1), ixz=(0, 2),
                                iyy=(1, 1), iyz=(1, 2), izz=(2, 2)).items():
            ia.set(key, '%.9g' % I[i, j])
        print(f"{name:7s} {b['part']:8s} {b['m']:7.4f}   {str(np.round(com * 1000, 2)):>32s}")

    tree.write(dst, xml_declaration=True, encoding='utf-8')
    print('written:', dst)


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
