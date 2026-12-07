"""Stage 1: constrained linear least squares on the equation of motion. Velocities, accelerations and commands through
the same 2 s Savitzky-Golay filter; with k+- fixed the model is linear in theta_1..theta_9 (all positive)."""
import numpy as np
from scipy.optimize import lsq_linear
from scipy.signal import savgol_filter
from model import B, KP, KN


def stage1(nu, mu, dt, win=2.0):
    n = int(win / dt) | 1
    nus = savgol_filter(nu, n, 3, axis=0)
    dnu = savgol_filter(nu, n, 3, deriv=1, delta=dt, axis=0)
    mus = savgol_filter(mu, n, 3, axis=0)
    tau = (np.where(mus >= 0, KP, KN) * mus * np.abs(mus)) @ B.T
    u, v, r = nus.T
    du, dv, dr = dnu.T
    z = np.zeros_like(u)
    rows = [np.c_[du, -v * r, z, u, abs(u) * u, z, z, z, z],
            np.c_[u * r, dv, z, z, z, v, abs(v) * v, z, z],
            np.c_[-u * v, u * v, dr, z, z, z, z, r, abs(r) * r]]
    A, b = [], []
    for i in range(3):                                   # each DOF with the same weight
        w = 1.0 / (np.std(tau[:, i]) * np.sqrt(len(u)))
        A.append(rows[i] * w)
        b.append(tau[:, i] * w)
    return lsq_linear(np.vstack(A), np.concatenate(b), bounds=(1e-4, np.inf)).x
