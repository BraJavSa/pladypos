"""Stage 3: output error on theta and the thrust gains k+, k- at once (thrust f = k+- mu|mu|, as in stages 1 and 2).

The data fix only the ratios theta / k (scaling theta and k+- together gives the same motion), so the fit runs with
k+ fixed (gauge) and theta and k+- are then scaled together by one absolute reference:
- default: min(m11, m22) = m_min (mass in air, m11 = m + added mass >= m): the smallest physical scale;
- thrust_ref = (mu, N): the measured thrust of one thruster at command mu (bollard test).
Start: stage 2.
"""
import numpy as np
from scipy.optimize import least_squares
from model import simulate, tau_of, PAPER, B
from stage2 import windows


def stage3(D, th2, m_min=25.0, thrust_ref=None, fs=50.0, max_nfev=300):
    MU, NU = windows(D, fs=fs)
    w = NU.reshape(-1, 3).std(0)
    kp = PAPER['k_pos']

    def res(z):
        c = dict(k_pos=kp, k_neg=float(np.exp(z[9])))
        r = ((simulate(NU[:, 0], tau_of(MU, c), np.exp(z[:9]), 1.0 / fs) - NU) / w).ravel()
        return np.nan_to_num(r, nan=1e3, posinf=1e3, neginf=-1e3)
    sol = least_squares(res, np.r_[np.log(th2), np.log(PAPER['k_neg'])], diff_step=1e-3, max_nfev=max_nfev)
    th, kn = np.exp(sol.x[:9]), float(np.exp(sol.x[9]))
    if thrust_ref is None:
        s = m_min / min(th[0], th[1])
    else:
        s = thrust_ref[1] / (kp * thrust_ref[0] ** 2)
    return th * s, dict(k_pos=kp * s, k_neg=kn * s)


def estimation_fit(D, th, c, fs=50.0, max_nfev=300):
    """Model of the state estimation: the best approximation of the motion, not a physical model. From stage 3, the
    thrust exponents are freed too, f = k+ mu^p+ (mu >= 0), -k- |mu|^p- (mu < 0); k+ is the gauge and the result is
    scaled to the masses of stage 3 (min(m11, m22) unchanged)."""
    MU, NU = windows(D, fs=fs)
    w = NU.reshape(-1, 3).std(0)
    kp = c['k_pos']

    def cur(z):
        return lambda mu: np.where(mu >= 0, kp * np.abs(mu) ** z[9], -np.exp(z[10]) * np.abs(mu) ** z[11])

    def res(z):
        r = ((simulate(NU[:, 0], cur(z)(MU) @ B.T, np.exp(z[:9]), 1.0 / fs) - NU) / w).ravel()
        return np.nan_to_num(r, nan=1e3, posinf=1e3, neginf=-1e3)
    lo, hi = np.full(12, -np.inf), np.full(12, np.inf)
    lo[[9, 11]], hi[[9, 11]] = 0.5, 3.0
    z0 = np.r_[np.log(th), 2.0, np.log(c['k_neg']), 2.0]
    sol = least_squares(res, np.clip(z0, lo + 1e-9, hi - 1e-9), bounds=(lo, hi), diff_step=1e-3, max_nfev=max_nfev)
    the = np.exp(sol.x[:9])
    s = min(th[0], th[1]) / min(the[0], the[1])
    return the * s, dict(k_pos=kp * s, p_pos=float(sol.x[9]), k_neg=float(np.exp(sol.x[10])) * s, p_neg=float(sol.x[11]))
