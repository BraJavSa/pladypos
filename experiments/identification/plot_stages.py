#!/usr/bin/env python3
"""Step 3. Stage 1 vs stage 2 vs measurements, per experiment (u, v, r). The simulated u, v include the ~300 ms
lag of the measured surge and sway velocities (same comparison as the identification).
Reads model.json (step 2). Output: stages.pdf / .png next to this script.
Usage:  python3 experiments/identification/plot_stages.py          (from the pladypos package root)
"""
import json
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import identify as idf  # noqa: E402

plt.rcParams.update({'font.size': 8.0, 'axes.labelsize': 8.0, 'xtick.labelsize': 6.5, 'ytick.labelsize': 6.5,
                     'font.family': 'serif', 'mathtext.fontset': 'cm', 'figure.facecolor': 'white',
                     'axes.linewidth': 0.7})
C_REAL, C_S1, C_S2 = '#000000', '#F97316', '#1D4ED8'


def main():
    M = json.loads((HERE / 'model.json').read_text())
    th1 = idf.dict_to_vec(M['stage1_least_squares'])
    th2 = idf.dict_to_vec(M['stage2_refined'])
    data = idf.load_experiments(idf.DATA_DIR)
    n = len(data)
    fig, axes = plt.subplots(n, 3, figsize=(7.16, 1.35 * n + 0.5), sharex='row')
    labels = [r'$u$ (m/s)', r'$v$ (m/s)', r'$r$ (rad/s)']
    for i, d in enumerate(data):
        s1 = idf.lag_uv(idf.simulate_fossen_velocities(d['t'], d['tau'], d['nu_meas'][0], th1))   # u, v with the sensor lag
        s2 = idf.lag_uv(idf.simulate_fossen_velocities(d['t'], d['tau'], d['nu_meas'][0], th2))
        for j in range(3):
            ax = axes[i, j]
            ax.plot(d['t'], d['nu_meas'][:, j], color=C_REAL, lw=0.7)
            ax.plot(d['t'], s1[:, j], color=C_S1, lw=0.8, ls='--')
            ax.plot(d['t'], s2[:, j], color=C_S2, lw=0.9)
            r1 = np.sqrt(np.mean((s1[:, j] - d['nu_meas'][:, j]) ** 2)); r2 = np.sqrt(np.mean((s2[:, j] - d['nu_meas'][:, j]) ** 2))
            ax.text(0.98, 0.95, f'RMSE {r1:.3f} / {r2:.3f}', transform=ax.transAxes, ha='right', va='top', fontsize=5.8,
                    bbox=dict(fc='white', ec='none', alpha=0.8, pad=1))
            ax.set_xlim(0, d['t'][-1]); ax.grid(True, color='#E5E7EB', lw=0.4); ax.tick_params(length=2, pad=1.5)
            if i == 0: ax.set_title(labels[j], fontsize=8.5, pad=3)
            if i == n - 1: ax.set_xlabel('Time (s)', labelpad=1)
        axes[i, 0].set_ylabel(f'Exp. {i + 1}', labelpad=2)
    fig.legend(handles=[Line2D([], [], color=C_REAL, lw=0.8, label='Measured'),
                        Line2D([], [], color=C_S1, lw=0.9, ls='--', label='Stage 1 (least squares)'),
                        Line2D([], [], color=C_S2, lw=1.0, label='Stage 2 (refined)')],
               loc='lower center', ncol=3, frameon=True, edgecolor='black', fontsize=7, bbox_to_anchor=(0.5, 0.0))
    fig.subplots_adjust(left=0.08, right=0.99, top=0.97, bottom=0.08, hspace=0.35, wspace=0.22)
    for e in ('pdf', 'png'):
        fig.savefig(HERE / f'stages.{e}', dpi=300)
    print(HERE / 'stages.pdf')


if __name__ == '__main__':
    main()
