#!/usr/bin/env python3
"""Step 1. Thrust curve of the PlaDyPos thrusters: Richards curve fitted to the quadratic thruster model F = K mu|mu| with the gains of Table I (thruster gain parameters,
T1..T4), averaged over the four thrusters (mu = normalized command in [-1, 1]).
    K+ = mean(6.75, 8.39, 9.97, 8.86),  K- = mean(-5.20, -3.29, -4.17, -4.21)
For n < 0 the force is K- n^2 (negative), since K- n|n| with K- < 0 would give a positive force.
The averaged curve is sampled and fitted with the same asymmetric Richards form used for the T100:
    T(mu) = A + (K - A) / (C + exp(-B (mu - M)))^(1/v)
Output: thrust_curve.json and thrust_curve.pdf next to this script.
Usage:  python3 experiments/identification/thrust_curve.py          (from the pladypos package root)
"""
import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent
KP = [6.75, 8.39, 9.97, 8.86]
KN = [-5.20, -3.29, -4.17, -4.21]


def richards(mu, A, K, B, v, C, M):
    return A + (K - A) / (C + np.exp(-B * (mu - M))) ** (1.0 / v)


def main():
    kp, kn = float(np.mean(KP)), float(np.mean(KN))
    mu = np.linspace(-1, 1, 401)
    # sign: K- < 0 in Table I gives the reverse thrust, so F = K- n^2 for n < 0 (K- n|n| would be positive there)
    F = np.where(mu >= 0, kp * mu * np.abs(mu), kn * mu ** 2)
    pos, neg = mu >= 0, mu < 0
    A_p, M_p = 1e-6, 1e-5
    fp = lambda q, m: richards(m, A_p, q[0], q[1], q[2], q[3], M_p)
    rp = least_squares(lambda q: fp(q, mu[pos]) - F[pos], [20.0, 2.5, 0.15, 1.5], bounds=([0.5, 0.01, 0.01, 0.0], [500.0, 50.0, 20.0, 50.0]))
    K_n, M_n = -1e-5, -1.0
    fn = lambda q, m: richards(m, q[0], K_n, q[1], q[2], q[3], M_n)
    rn = least_squares(lambda q: fn(q, mu[neg]) - F[neg], [-10.0, 2.6, 0.7, 0.9], bounds=([-500.0, 0.01, 0.01, 0.0], [-0.5, 50.0, 20.0, 50.0]))
    Kp_, Bp, vp, Cp = rp.x; An, Bn, vn, Cn = rn.x
    par = {'A_pos': A_p, 'K_pos': Kp_, 'B_pos': Bp, 'v_pos': vp, 'C_pos': Cp, 'M_pos': M_p, 'maxForceFwd': float(fp(rp.x, 1.0)),
           'A_neg': An, 'K_neg': K_n, 'B_neg': Bn, 'v_neg': vn, 'C_neg': Cn, 'M_neg': M_n, 'maxForceRev': float(fn(rn.x, -1.0)),
           'deadzone': 0.01}
    par = {k: float(round(v, 6)) for k, v in par.items()}
    out = {'source': 'Table I, thruster gain parameters (F = K n|n|), averaged over T1..T4',
           'K_pos_mean': kp, 'K_neg_mean': kn, 'command': 'mu = (PWM - 1500) / 400 = n',
           'rmse_forward_N': float(np.sqrt(np.mean(rp.fun ** 2))), 'rmse_reverse_N': float(np.sqrt(np.mean(rn.fun ** 2))),
           'richards': par}
    (HERE / 'thrust_curve.json').write_text(json.dumps(out, indent=4))
    print(json.dumps(out, indent=2))
    plt.rcParams.update({'font.size': 9, 'font.family': 'serif', 'mathtext.fontset': 'cm'})
    fig, ax = plt.subplots(figsize=(3.5, 2.4))
    for k, (a, b) in enumerate(zip(KP, KN)):
        ax.plot(mu, np.where(mu >= 0, a * mu * np.abs(mu), b * mu ** 2), color='#9CA3AF', lw=0.6, label='$T_1$--$T_4$' if k == 0 else None)
    ax.plot(mu, F, color='black', lw=1.0, ls='--', label=r'Mean $\bar K$')
    ax.plot(mu, np.where(mu >= 0, fp(rp.x, mu), fn(rn.x, mu)), color='#B22222', lw=1.0, label='Richards fit')
    ax.set_xlabel(r'Command $\mu$'); ax.set_ylabel('Thrust (N)'); ax.grid(True, color='#E5E7EB', lw=0.5)
    ax.legend(frameon=True, edgecolor='black', fontsize=7)
    fig.tight_layout(); fig.savefig(HERE / 'thrust_curve.pdf', dpi=300); fig.savefig(HERE / 'thrust_curve.png', dpi=200)


if __name__ == '__main__':
    main()
