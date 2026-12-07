"""Figures of the identification: measured velocities vs one open-loop simulation of the whole record."""
import matplotlib
matplotlib.use('Agg')
import matplotlib.patches as mp                     # noqa: E402
import matplotlib.pyplot as plt                     # noqa: E402
import numpy as np                                  # noqa: E402
import validate as V                                # noqa: E402

INK, SIM = '#222222', '#257de0'
SHADE = {'reposition': '#fbf3e4', 'coast': '#efefef'}


def fig_full(D, th, sim, out, title):
    plt.rcParams.update({'font.size': 9, 'axes.spines.top': False, 'axes.spines.right': False, 'axes.grid': True,
                         'grid.color': '#e6e6e6', 'grid.linewidth': 0.6, 'legend.frameon': False})
    t = D['t'] - D['t'][0]
    ph = [(ts - D['t'][0], j) for ts, j in V.phases(D)]
    if ph and ph[0][1]['phase'] == 'run' and ph[0][0] > 0.5:       # the bag starts during the first repositioning
        ph.insert(0, (0.0, dict(ph[0][1], phase='reposition')))
    fig, ax = plt.subplots(4, 1, figsize=(14, 9.5), sharex=True, gridspec_kw={'height_ratios': [1, 1, 1, 0.9]})
    for x in ax:
        for n, (ts, j) in enumerate(ph):
            te = ph[n + 1][0] if n + 1 < len(ph) else t[-1]
            if j['phase'] in SHADE:
                x.axvspan(ts, te, color=SHADE[j['phase']], lw=0)
    for ts, j in ph:
        if j['phase'] == 'run':
            ax[0].text(ts + 0.3, 1.02, j['name'], transform=ax[0].get_xaxis_transform(), fontsize=8, color='#333')
    for i, lab in enumerate(['u [m/s]', 'v [m/s]', 'r [rad/s]']):
        ax[i].plot(t, D['nu'][:, i], color=INK, lw=1.4, label='measured (camera + gyro)')
        ax[i].plot(t, sim[:, i], color=SIM, lw=1.4, label='model (open loop)')
        e = np.sqrt(np.mean((sim[:, i] - D['nu'][:, i]) ** 2))
        ax[i].text(0.995, 0.96, f'RMSE {e:.3f}', transform=ax[i].transAxes, ha='right', va='top', fontsize=8.5)
        ax[i].set_ylabel(lab)
    for m, c in enumerate(['#257de0', '#00b894', '#6a4ce2', '#f2a600']):
        ax[3].plot(t, D['mu'][:, m], color=c, lw=1.0, label=['RF', 'LF', 'RB', 'LB'][m])
    ax[3].set_ylabel('command $\\mu$'); ax[3].set_xlabel('t [s]'); ax[3].set_xlim(0, t[-1])
    ax[3].legend(ncol=4, loc='lower left', fontsize=8)
    h, l = ax[0].get_legend_handles_labels()
    h += [mp.Patch(color=SHADE['reposition']), mp.Patch(color=SHADE['coast'])]
    l += ['repositioning (PD)', 'coast-down (thrusters off)']
    fig.legend(h, l, ncol=4, loc='upper left', bbox_to_anchor=(0.01, 0.965), fontsize=9)
    fig.suptitle(title + ': one open-loop simulation from the first measured velocity, driven by the recorded commands',
                 x=0.01, ha='left', fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, 0.935))
    fig.savefig(out, dpi=130)
    plt.close(fig)
