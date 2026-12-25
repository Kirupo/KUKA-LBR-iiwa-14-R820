#!/usr/bin/env python3
"""Kinematics for the iiwa 14, built directly from the URDF.

No ROS, no MATLAB, no toolbox -- just numpy and the URDF file. Because the
chain is read from the same kuka_iiwa14.urdf that robot_state_publisher uses,
every angle computed here means exactly what RViz shows. That matters: the
D-H table in the MATLAB project uses a different zero pose, so an IK solution
written against the D-H convention would not line up with the URDF model.

Provides
    Chain.fk(q)            -> 4x4 tool pose
    Chain.jacobian(q)      -> 6x7 geometric Jacobian [linear; angular]
    Chain.ik(target, q0)   -> damped least squares inverse kinematics
"""
from __future__ import annotations

import xml.etree.ElementTree as ET

import numpy as np


# --------------------------------------------------------------------------
def rpy_to_matrix(r: float, p: float, y: float) -> np.ndarray:
    """URDF fixed-axis roll-pitch-yaw: R = Rz(yaw) Ry(pitch) Rx(roll)."""
    cr, sr = np.cos(r), np.sin(r)
    cp, sp = np.cos(p), np.sin(p)
    cy, sy = np.cos(y), np.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp,     cp * sr,                cp * cr],
    ])


def axis_angle_to_matrix(axis: np.ndarray, angle: float) -> np.ndarray:
    """Rodrigues' rotation formula."""
    a = axis / np.linalg.norm(axis)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(angle) * K + (1.0 - np.cos(angle)) * (K @ K)


def homogeneous(R: np.ndarray, p: np.ndarray) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = p
    return T


# --------------------------------------------------------------------------
class Joint:
    def __init__(self, name, jtype, origin_xyz, origin_rpy, axis, limits):
        self.name = name
        self.type = jtype
        self.T_origin = homogeneous(rpy_to_matrix(*origin_rpy), np.array(origin_xyz))
        self.axis = np.array(axis, dtype=float)
        self.limits = limits          # (lower, upper) or None for fixed

    def transform(self, q: float) -> np.ndarray:
        if self.type == 'fixed':
            return self.T_origin
        return self.T_origin @ homogeneous(
            axis_angle_to_matrix(self.axis, q), np.zeros(3))


class Chain:
    """The serial chain from the URDF's root link to its last link."""

    def __init__(self, urdf_path: str):
        root = ET.parse(urdf_path).getroot()
        self.joints: list[Joint] = []
        for j in root.findall('joint'):
            o = j.find('origin')
            xyz = [float(v) for v in (o.get('xyz', '0 0 0').split())] if o is not None else [0, 0, 0]
            rpy = [float(v) for v in (o.get('rpy', '0 0 0').split())] if o is not None else [0, 0, 0]
            a = j.find('axis')
            axis = [float(v) for v in a.get('xyz').split()] if a is not None else [0, 0, 1]
            lim = j.find('limit')
            limits = (float(lim.get('lower')), float(lim.get('upper'))) if lim is not None else None
            self.joints.append(Joint(j.get('name'), j.get('type'), xyz, rpy, axis, limits))

        self.movable = [k for k, j in enumerate(self.joints) if j.type != 'fixed']
        self.n = len(self.movable)
        self.names = [self.joints[k].name for k in self.movable]
        self.lower = np.array([self.joints[k].limits[0] for k in self.movable])
        self.upper = np.array([self.joints[k].limits[1] for k in self.movable])

    # -- forward kinematics -------------------------------------------------
    def frames(self, q) -> list[np.ndarray]:
        """World pose of every joint frame, plus the tool frame last."""
        q = np.asarray(q, dtype=float)
        T = np.eye(4)
        out = [T.copy()]
        qi = 0
        for j in self.joints:
            if j.type == 'fixed':
                T = T @ j.transform(0.0)
            else:
                T = T @ j.transform(q[qi])
                qi += 1
            out.append(T.copy())
        return out

    def fk(self, q) -> np.ndarray:
        return self.frames(q)[-1]

    # -- geometric Jacobian -------------------------------------------------
    def jacobian(self, q) -> np.ndarray:
        """6x7, rows ordered [linear; angular], expressed in the world frame."""
        F = self.frames(q)
        p_e = F[-1][:3, 3]
        J = np.zeros((6, self.n))
        col = 0
        for k, j in enumerate(self.joints):
            if j.type == 'fixed':
                continue
            # frame AFTER applying joint k's own origin+rotation is F[k+1];
            # the axis of rotation lives in that frame
            T_k = F[k + 1]
            z = T_k[:3, :3] @ j.axis
            z = z / np.linalg.norm(z)
            p = T_k[:3, 3]
            J[:3, col] = np.cross(z, p_e - p)
            J[3:, col] = z
            col += 1
        return J

    # -- inverse kinematics -------------------------------------------------
    def ik(self, T_target, q_seed, iters=200, tol=1e-9, lam=1e-3, clamp=True):
        """Damped least squares. Returns (q, converged, iterations, error)."""
        q = np.array(q_seed, dtype=float).copy()
        err = np.inf
        for it in range(1, iters + 1):
            T = self.fk(q)
            e_p = T_target[:3, 3] - T[:3, 3]
            Re = T_target[:3, :3] @ T[:3, :3].T
            e_o = 0.5 * np.array([Re[2, 1] - Re[1, 2],
                                  Re[0, 2] - Re[2, 0],
                                  Re[1, 0] - Re[0, 1]])
            e = np.concatenate([e_p, e_o])
            err = np.linalg.norm(e)
            if err < tol:
                return q, True, it, err
            J = self.jacobian(q)
            dq = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), e)
            # keep each step modest so the solver cannot leap across a singularity
            m = np.max(np.abs(dq))
            if m > 0.2:
                dq *= 0.2 / m
            q = q + dq
            if clamp:
                q = np.clip(q, self.lower, self.upper)
        return q, False, iters, err

    def manipulability(self, q) -> float:
        J = self.jacobian(q)
        return float(np.sqrt(max(0.0, np.linalg.det(J @ J.T))))


# --------------------------------------------------------------------------
def quintic(u: float) -> float:
    """Ease 0 -> 1 with zero velocity and acceleration at both ends."""
    u = min(max(u, 0.0), 1.0)
    return 10.0 * u ** 3 - 15.0 * u ** 4 + 6.0 * u ** 5


def star_points(centre: np.ndarray, radius: float, plane=('y', 'z')) -> np.ndarray:
    """Six waypoints tracing a pentagram, stroke order 1-3-5-2-4-1."""
    order = [0, 2, 4, 1, 3, 0]
    ang = np.deg2rad(90 + 72 * np.array(order))
    idx = {'x': 0, 'y': 1, 'z': 2}
    P = np.tile(np.asarray(centre, dtype=float), (6, 1))
    P[:, idx[plane[0]]] += radius * np.cos(ang)
    P[:, idx[plane[1]]] += radius * np.sin(ang)
    return P
