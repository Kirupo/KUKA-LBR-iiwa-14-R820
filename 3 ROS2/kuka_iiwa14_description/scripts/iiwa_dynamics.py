#!/usr/bin/env python3
"""Rigid-body dynamics of the iiwa 14, read from the URDF.

This is the model the torque controller uses. It knows only what ROS knows:
the robot_description (kuka_iiwa14.urdf), its joint frames and the masses,
centres of mass and inertia tensors in its <inertial> blocks. It never sees
the plant's CAD model, so the controller works with a real, small model
error: 0.5 % in M(q), about 1 % in g(q), and a few millimetres of joint-axis
offset between the ideal D-H URDF and the CAD assembly.

    Model.rnea(q, qd, qdd)  ->  M(q) qdd + C(q,qd) qd + g(q)   (Newton-Euler)
    Model.mass(q)           ->  M(q), 7x7
    Model.bias(q, qd)       ->  C(q,qd) qd + g(q)
    Model.gravity(q)        ->  g(q)
    Model.tool(q)           ->  4x4 tool pose (the same frame Chain.fk returns)
    Model.jacobian(q)       ->  6x7 geometric Jacobian [linear; angular]
    Model.jdot_qd(q, qd)    ->  Jdot(q,qd) qd, 6-vector

Everything is expressed in the world (base) frame, joint senses as in the
URDF (the D-H senses). No ROS imports: the module can be tested on its own.
"""
from __future__ import annotations

import os
import sys
import xml.etree.ElementTree as ET

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from iiwa_kinematics import Chain, rpy_to_matrix   # noqa: E402

G_WORLD = np.array([0.0, 0.0, -9.81])


class Model:

    def __init__(self, urdf_path: str):
        self.chain = Chain(urdf_path)
        root = ET.parse(urdf_path).getroot()

        # child link of every joint, in the order Chain stores them
        child = [j.find('child').get('link') for j in root.findall('joint')]
        inert = {}
        for link in root.findall('link'):
            i = link.find('inertial')
            if i is None:
                continue
            o = i.find('origin')
            xyz = np.array([float(v) for v in o.get('xyz', '0 0 0').split()]) if o is not None else np.zeros(3)
            rpy = [float(v) for v in o.get('rpy', '0 0 0').split()] if o is not None else [0, 0, 0]
            m = float(i.find('mass').get('value'))
            a = i.find('inertia').attrib
            I = np.array([[float(a['ixx']), float(a['ixy']), float(a['ixz'])],
                          [float(a['ixy']), float(a['iyy']), float(a['iyz'])],
                          [float(a['ixz']), float(a['iyz']), float(a['izz'])]])
            R = rpy_to_matrix(*rpy)
            inert[link.get('name')] = (m, xyz, R @ I @ R.T)

        # One rigid body per movable joint. A body fixed to the one before it
        # (the welder on link 7) is lumped into that body, in its frame.
        self.n = self.chain.n
        self.mass_ = np.zeros(self.n)
        self.com_ = np.zeros((self.n, 3))        # in the body (joint) frame
        self.inertia_ = np.zeros((self.n, 3, 3))  # about the body's COM, body frame
        body = -1
        T_rel = np.eye(4)                         # fixed-joint offset from the body frame
        parts = [[] for _ in range(self.n)]
        for k, j in enumerate(self.chain.joints):
            if j.type != 'fixed':
                body += 1
                T_rel = np.eye(4)
            else:
                if body < 0:
                    continue                      # fixed joints before joint 1 belong to the base
                T_rel = T_rel @ j.T_origin
            name = child[k]
            if name in inert and body >= 0:
                m, c, I = inert[name]
                R, p = T_rel[:3, :3], T_rel[:3, 3]
                parts[body].append((m, p + R @ c, R @ I @ R.T))
        for b in range(self.n):
            m = sum(pt[0] for pt in parts[b])
            c = sum(pt[0] * pt[1] for pt in parts[b]) / m
            I = np.zeros((3, 3))
            for mi, ci, Ii in parts[b]:
                d = ci - c
                I += Ii + mi * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
            self.mass_[b], self.com_[b], self.inertia_[b] = m, c, I

    # ------------------------------------------------------------------
    def _bodies(self, q):
        """World frame of every movable joint (= its body frame) and the tool."""
        F = self.chain.frames(q)
        T, z = [], []
        for k, j in enumerate(self.chain.joints):
            if j.type == 'fixed':
                continue
            Tk = F[k + 1]
            T.append(Tk)
            z.append(Tk[:3, :3] @ (j.axis / np.linalg.norm(j.axis)))
        return T, np.array(z), F[-1]

    def rnea(self, q, qd, qdd, gravity=True, frames=None):
        """Recursive Newton-Euler in the world frame."""
        T, z, _ = frames if frames is not None else self._bodies(q)
        n = self.n
        w = np.zeros(3)
        wd = np.zeros(3)
        a = -G_WORLD if gravity else np.zeros(3)      # base acceleration trick
        p_prev = np.zeros(3)
        f_c, n_c, r_c, p_j = [], [], [], []
        for i in range(n):
            p = T[i][:3, 3]
            dp = p - p_prev
            a = a + _x(wd, dp) + _x(w, _x(w, dp))      # joint origin
            zi = z[i]
            wd = wd + zi * qdd[i] + _x(w, zi * qd[i])
            w = w + zi * qd[i]
            R = T[i][:3, :3]
            rc = R @ self.com_[i]
            ac = a + _x(wd, rc) + _x(w, _x(w, rc))
            Iw = R @ self.inertia_[i] @ R.T
            f_c.append(self.mass_[i] * ac)
            n_c.append(Iw @ wd + _x(w, Iw @ w))
            r_c.append(rc)
            p_j.append(p)
            p_prev = p
        tau = np.zeros(n)
        f = np.zeros(3)
        mom = np.zeros(3)
        for i in range(n - 1, -1, -1):
            if i < n - 1:
                mom = mom + _x(p_j[i + 1] - p_j[i], f)  # child's moment moved to this joint
            mom = mom + n_c[i] + _x(r_c[i], f_c[i])
            f = f + f_c[i]
            tau[i] = z[i] @ mom
        return tau

    def mass(self, q, frames=None):
        """M(q) = sum over bodies of m Jv'Jv + Jw' I Jw (composite form)."""
        T, z, _ = frames if frames is not None else self._bodies(q)
        n = self.n
        P = np.array([Ti[:3, 3] for Ti in T])                       # joint origins
        R = np.array([Ti[:3, :3] for Ti in T])
        C = P + np.einsum('ijk,ik->ij', R, self.com_)                 # COMs, world
        low = np.tril(np.ones((n, n)))                                # body i moved by joints k <= i
        Jv = np.cross(z[None, :, :], C[:, None, :] - P[None, :, :]) * low[:, :, None]   # (i,k,3)
        Jw = z[None, :, :] * low[:, :, None]
        Iw = np.einsum('iab,ibc,idc->iad', R, self.inertia_, R)
        M = np.einsum('i,ika,ila->kl', self.mass_, Jv, Jv) + np.einsum('ika,iab,ilb->kl', Jw, Iw, Jw)
        return 0.5 * (M + M.T)

    def bias(self, q, qd, frames=None):
        return self.rnea(q, qd, np.zeros(self.n), gravity=True, frames=frames)

    def gravity(self, q, frames=None):
        z = np.zeros(self.n)
        return self.rnea(q, z, z, gravity=True, frames=frames)

    # ------------------------------------------------------------------
    def tool(self, q, frames=None):
        return (frames if frames is not None else self._bodies(q))[2]

    def jacobian(self, q, frames=None):
        """6x7 geometric Jacobian of the tool frame, [linear; angular]."""
        T, z, Te = frames if frames is not None else self._bodies(q)
        P = np.array([Ti[:3, 3] for Ti in T])
        return np.vstack([np.cross(z, Te[:3, 3] - P).T, z.T])

    def jdot_qd(self, q, qd, frames=None):
        """Jdot(q,qd) qd, analytic. Column k: d/dt [z_k x (p_e - p_k); z_k]."""
        T, z, Te = frames if frames is not None else self._bodies(q)
        n = self.n
        P = np.array([Ti[:3, 3] for Ti in T])
        pe = Te[:3, 3]
        w = np.cumsum(z * qd[:, None], axis=0)          # angular velocity of body k
        zd = np.cross(w, z)                              # dz_k/dt (z_k turns with body k)
        J = self.jacobian(q, (T, z, Te))
        ve = J[:3] @ qd
        # velocity of joint origin k: sum over j < k of z_j x (p_k - p_j) qd_j
        vp = np.zeros((n, 3))
        for k in range(1, n):
            vp[k] = vp[k - 1] + _x(w[k - 1], P[k] - P[k - 1])
        Jd_lin = np.cross(zd, pe - P) + np.cross(z, ve - vp)
        return np.concatenate([Jd_lin.T @ qd, zd.T @ qd])


def _x(a, b):
    """3-vector cross product, cheaper than np.cross for single vectors."""
    return np.array([a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]])


def orientation_error(R_des, R):
    """Angle-axis orientation error (Siciliano eq. 3.85), world frame."""
    Re = R_des @ R.T
    return 0.5 * np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])
