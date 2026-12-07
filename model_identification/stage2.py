"""Stage 2: output error. Open-loop simulation of (u, v, r) over 6 s windows (every 2 s) from the measured initial
velocity, driven by the recorded commands; theta_1..theta_9 refined from stage 1 (log-parametrized, positive)."""
import numpy as np
from scipy.optimize import least_squares
from model import tau_of, simulate


def windows(D, L=6.0, step=2.0, fs=50.0):
    n, s = int(L * fs), int(step * fs)
    idx = [k for k in range(0, len(D['t']) - n, s) if not D['gap'][k:k + n].any()]
    return np.array([D['mu'][k:k + n] for k in idx]), np.array([D['nu'][k:k + n] for k in idx])


def stage2(D, th0, fs=50.0):
    MU, NU = windows(D, fs=fs)
    TAU = tau_of(MU)
    w = NU.reshape(-1, 3).std(0)                         # each DOF with the same weight

    def res(z):
        r = ((simulate(NU[:, 0], TAU, np.exp(z), 1.0 / fs) - NU) / w).ravel()
        return np.nan_to_num(r, nan=1e3, posinf=1e3, neginf=-1e3)
    sol = least_squares(res, np.log(np.maximum(th0, 1e-3)), diff_step=1e-3, max_nfev=300)
    return np.exp(sol.x)
