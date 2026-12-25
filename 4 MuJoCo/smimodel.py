"""Exact reconstruction of the Simscape Multibody model of the KUKA LBR iiwa 14
from the smimport data file (AssemMain_DataFile.m).

Simscape joint semantics: for a joint between a parent P and a child C,
    B = base frame of the joint, expressed in P's reference frame
    F = follower frame of the joint, expressed in C's reference frame
and the revolute primitive turns F about the common z axis of B, so
    T_world_C = T_world_P @ B @ Rz(q) @ inv(F)
Units in the data file are mm, kg, kg*mm^2, deg. Converted to SI here.
"""
import re
import numpy as np

DATAFILE = 'AssemMain_DataFile.m'


# ------------------------------------------------------------------ parsing
def _vec(s):
    return np.array([float(x) for x in s.replace(',', ' ').split()])


def parse(path=DATAFILE):
    txt = open(path).read()
    rt, sol, rj = {}, {}, {}
    for kind, store in (('RigidTransform', rt), ('Solid', sol), ('RevoluteJoint', rj)):
        for m in re.finditer(r'smiData\.%s\((\d+)\)\.([\w.]+)\s*=\s*(.+?);' % kind, txt):
            i, field, val = int(m.group(1)), m.group(2), m.group(3).strip()
            d = store.setdefault(i, {})
            if val.startswith('['):
                d[field] = _vec(val.strip('[]'))
            elif val.startswith('"'):
                d[field] = val.strip('"')
            else:
                d[field] = float(val)
    return rt, sol, rj


def axis_angle(axis, angle):
    n = np.linalg.norm(axis)
    if n < 1e-12 or abs(angle) < 1e-15:
        return np.eye(3)
    k = np.asarray(axis) / n
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * K @ K


def homog(R, p):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = p
    return T


def Rz(q):
    c, s = np.cos(q), np.sin(q)
    return homog(np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]), np.zeros(3))


# ------------------------------------------------------------------- model
class SimscapeIiwa:
    """Serial chain base -> link1 ... link7 -> Welder, as in the CAD export."""

    # instance names in chain order
    CHAIN = ['base-1', 'link 1-1', 'link 2-1', 'link 3-1', 'link 4-1',
             'link 5-1', 'link 6-1', 'link 7-2', 'Welder-1']

    def __init__(self, path=DATAFILE):
        rt, sol, rj = parse(path)
        byid = {d['ID']: d for d in rt.values() if d.get('ID')}

        def T_of(key):
            d = byid[key]
            return homog(axis_angle(d['axis'], d['angle']), d['translation'] / 1000.0)

        # joint frames, in chain order
        self.B, self.F, self.q_asm = [], [], []
        jpos = {d['ID']: d['Rz.Pos'] for d in rj.values() if d.get('ID')}
        for p, c in zip(self.CHAIN[:-1], self.CHAIN[1:]):
            key = '%s:-:%s' % (p, c)
            self.B.append(T_of('B[%s]' % key))
            self.F.append(T_of('F[%s]' % key))
            self.q_asm.append(np.deg2rad(jpos['[%s]' % key]))
        self.q_asm = np.array(self.q_asm)          # 8 values: A1..A7, welder

        # inertial data, keyed by part name, in each part's reference frame
        part_of = {'base-1': 'base', 'Welder-1': 'Welder'}
        for i in range(1, 8):
            part_of['link %d-%s' % (i, '2' if i == 7 else '1')] = 'link %d' % i
        self.body = []
        for inst in self.CHAIN:
            part = part_of[inst]
            s = next(v for v in sol.values() if v.get('ID', '').startswith(part + '*'))
            m = s['mass']
            com = s['CoM'] / 1000.0
            Ixx, Iyy, Izz = s['MoI'] * 1e-6
            Iyz, Izx, Ixy = s['PoI'] * 1e-6           # Simscape order [Iyz Izx Ixy]
            I = np.array([[Ixx, Ixy, Izx], [Ixy, Iyy, Iyz], [Izx, Iyz, Izz]])
            self.body.append(dict(name=inst, part=part, m=m, com=com, I=I))

    # ------------------------------------------------------------- kinematics
    def frames(self, q7, q_welder=None):
        """World transform of every body reference frame. q7 = A1..A7 (rad)."""
        qw = self.q_asm[7] if q_welder is None else q_welder
        q = np.append(np.asarray(q7, float), qw)
        T = [np.eye(4)]                              # base fixed at world
        for k in range(8):
            T.append(T[-1] @ self.B[k] @ Rz(q[k]) @ np.linalg.inv(self.F[k]))
        return T                                      # 9 frames

    def joint_axes(self, q7):
        """World origin and z-axis of each of the 7 actuated joints."""
        T = self.frames(q7)
        out = []
        for k in range(7):
            Tj = T[k] @ self.B[k]
            out.append((Tj[:3, 3].copy(), Tj[:3, 2].copy()))
        return out

    # -------------------------------------------------------------- dynamics
    def _jacobians(self, q7):
        T = self.frames(q7)
        axes = self.joint_axes(q7)
        Js = []
        for b in range(1, 9):                        # moving bodies 1..8
            R = T[b][:3, :3]
            pc = T[b][:3, :3] @ self.body[b]['com'] + T[b][:3, 3]
            Jv = np.zeros((3, 7))
            Jw = np.zeros((3, 7))
            for k in range(min(b, 7)):               # joints that move body b
                o, z = axes[k]
                Jv[:, k] = np.cross(z, pc - o)
                Jw[:, k] = z
            Js.append((Jv, Jw, R, pc))
        return Js

    def mass_matrix(self, q7):
        M = np.zeros((7, 7))
        for (Jv, Jw, R, _), b in zip(self._jacobians(q7), self.body[1:]):
            Iw = R @ b['I'] @ R.T
            M += b['m'] * Jv.T @ Jv + Jw.T @ Iw @ Jw
        return M

    def gravity(self, q7, g=9.80665):
        gv = np.array([0, 0, -g])
        tau = np.zeros(7)
        for (Jv, _, _, _), b in zip(self._jacobians(q7), self.body[1:]):
            tau -= Jv.T @ (b['m'] * gv)
        return tau

    def coriolis(self, q7, qd, h=1e-6):
        """C(q,qd) qd from the Christoffel form, using numerical dM/dq."""
        q7 = np.asarray(q7, float)
        dM = []
        for k in range(7):
            e = np.zeros(7); e[k] = h
            dM.append((self.mass_matrix(q7 + e) - self.mass_matrix(q7 - e)) / (2 * h))
        c = np.zeros(7)
        for i in range(7):
            for j in range(7):
                for k in range(7):
                    c[i] += 0.5 * (dM[k][i, j] + dM[j][i, k] - dM[i][j, k]) * qd[j] * qd[k]
        return c

    def tool_point(self, q7, offset=None):
        """Origin of the Welder frame, or a point given in the Welder frame."""
        T = self.frames(q7)[8]
        p = np.zeros(3) if offset is None else np.asarray(offset)
        return T[:3, :3] @ p + T[:3, 3]
