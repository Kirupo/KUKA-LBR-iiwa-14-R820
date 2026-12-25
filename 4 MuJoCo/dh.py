import numpy as np
ALPHA = np.deg2rad([-90, 90, 90, -90, -90, 90, 0])
D = np.array([0.360, 0, 0.420, 0, 0.400, 0, 0.126])
def dhA(a, al, d, th):
    ct, st, ca, sa = np.cos(th), np.sin(th), np.cos(al), np.sin(al)
    return np.array([[ct, -st*ca, st*sa, a*ct], [st, ct*ca, -ct*sa, a*st], [0, sa, ca, d], [0, 0, 0, 1]])
def dh_frames(q):
    T = [np.eye(4)]
    for i in range(7):
        T.append(T[-1] @ dhA(0, ALPHA[i], D[i], q[i]))
    return T
def dh_axes(q):
    T = dh_frames(q)
    return [(T[i][:3, 3], T[i][:3, 2]) for i in range(7)]
def dh_tool(q):
    return dh_frames(q)[7][:3, 3]
