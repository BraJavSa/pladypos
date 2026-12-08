"""Preprocess a bag (npz) into uniform 50 Hz signals: mu (4), nu = (u, v, r) body, eta = (x, y, psi)."""
import numpy as np
from scipy.signal import butter, filtfilt
FS = 50.0
def lp(x, fc, order=2):
    b, a = butter(order, fc / (FS / 2)); return filtfilt(b, a, x, axis=0)
def prep(f, cam_delay=0.10, fc_pos=1.5, fc_bias=0.15):
    d = np.load(f); c = d['cam']; i = d['imu']; p = d['pwm']
    if 'fb' in d.files and len(d['fb']) > 100:     # applied commands (Arduino feedback) when recorded
        p = d['fb']
    tc = c[:, 0] - cam_delay                       # camera at its (estimated) image time, USV clock
    t = np.arange(max(tc[0], i[0, 0], p[0, 0]) + 0.5, min(tc[-1], i[-1, 0], p[-1, 0]) - 0.5, 1 / FS)
    x = np.interp(t, tc, c[:, 2]); y = np.interp(t, tc, c[:, 3]); psic = np.interp(t, tc, np.unwrap(c[:, 4]))
    g = np.interp(t, i[:, 0], i[:, 4])
    ig = np.cumsum(g) / FS
    psi = ig + lp(psic - ig, fc_bias)              # gyro at high frequency, camera below fc_bias (drifting gyro bias)
    r = np.gradient(psi, 1 / FS)
    xs, ys = lp(x, fc_pos), lp(y, fc_pos)
    dx, dy = np.gradient(xs, 1 / FS), np.gradient(ys, 1 / FS)
    u = np.cos(psi) * dx + np.sin(psi) * dy; v = -np.sin(psi) * dx + np.cos(psi) * dy
    # commands: zero-order hold of /usv5/motor_feedback, else /usv5/pwm_out (USV clock)
    k = np.clip(np.searchsorted(p[:, 0], t, side='right') - 1, 0, len(p) - 1)
    mu = p[k, 1:5]
    # camera gaps: mark samples farther than 0.25 s from a camera frame
    j = np.clip(np.searchsorted(tc, t), 1, len(tc) - 1)
    gap = np.minimum(abs(t - tc[j - 1]), abs(tc[j] - t)) > 0.25
    return dict(t=t, mu=mu, nu=np.c_[u, v, r], eta=np.c_[xs, ys, psi], gap=gap, segt=d['segt'], segs=d['segs'])
