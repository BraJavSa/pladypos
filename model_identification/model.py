"""3-DOF model of PlaDyPos with the thrust model f = k+- mu|mu| (FRD body frame, thrusters RF, LF, RB, LB)."""
import numpy as np

A = np.deg2rad([-45, 45, -135, 135])
P = np.array([[.325, .325], [.325, -.325], [-.325, .325], [-.325, -.325]])
B = np.vstack([np.cos(A), np.sin(A), P[:, 0] * np.sin(A) - P[:, 1] * np.cos(A)])
KP, KN = 8.4925, 4.2175                       # thrust gains k+, k- [N] (fixed, averaged thruster gains)
NAMES = ['m11', 'm22', 'm33', 'Xu', 'Xuu', 'Yv', 'Yvv', 'Nr', 'Nrr']   # theta_1..theta_9


def thrust(mu, kp=KP, kn=KN):
    return np.where(mu >= 0, kp, kn) * mu * np.abs(mu)


def tau_of(mu, kp=KP, kn=KN):
    return thrust(mu, kp, kn) @ B.T


def f(nu, tau, th):
    """nu_dot of  theta_1 u' - theta_2 v r + (theta_4 + theta_5 |u|) u = Tu  (and sway, yaw)."""
    u, v, r = nu[..., 0], nu[..., 1], nu[..., 2]
    du = (tau[..., 0] + th[1] * v * r - (th[3] + th[4] * abs(u)) * u) / th[0]
    dv = (tau[..., 1] - th[0] * u * r - (th[5] + th[6] * abs(v)) * v) / th[1]
    dr = (tau[..., 2] - (th[1] - th[0]) * u * v - (th[7] + th[8] * abs(r)) * r) / th[2]
    return np.stack([du, dv, dr], -1)


def simulate(nu0, tau, th, dt):
    """Open-loop velocities: nu0 (N, 3), tau (N, K, 3) -> nu (N, K, 3), midpoint rule."""
    N, K, _ = tau.shape
    out = np.empty((N, K, 3))
    nu = nu0.copy()
    with np.errstate(all='ignore'):
        for k in range(K):
            out[:, k] = nu
            a = f(nu, tau[:, k], th)
            nu = nu + dt * f(nu + 0.5 * dt * a, tau[:, k], th)
    return out
