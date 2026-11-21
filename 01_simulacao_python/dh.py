# dh.py
import numpy as np

def rot_z(theta):
    """Rotação em torno de Z. Ângulo em radianos."""
    c, s = np.cos(theta), np.sin(theta)

    return np.array([
        [c, -s, 0, 0],
        [s,  c, 0, 0],
        [0,  0, 1, 0],
        [0,  0, 0, 1],
    ], dtype=float)

def trans_z(d):
    T = np.eye(4)
    T[2, 3] = d
    return T

def trans_x(a):
    T = np.eye(4)
    T[0, 3] = a
    return T

def rot_x(alpha):
    """Rotação em torno de X. Ângulo em radianos."""
    c, s = np.cos(alpha), np.sin(alpha)

    return np.array([
        [1, 0,  0, 0],
        [0, c, -s, 0],
        [0, s,  c, 0],
        [0, 0,  0, 1],
    ], dtype=float)

def calcular_matriz_dh(d, theta, a, alpha):
    """Equivalente a Tz(d) @ Rz(theta) @ Tx(a) @ Rx(alpha)."""
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)

    return np.array([
        [ct, -st * ca,  st * sa, a * ct],
        [st,  ct * ca, -ct * sa, a * st],
        [0,        sa,       ca,      d],
        [0,         0,        0,      1],
    ], dtype=float)
