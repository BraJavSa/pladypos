"""Open-loop simulation of the executed segments (run + coast-down) and of whole records."""
import json
import numpy as np
from model import tau_of, simulate


def phases(D):
    return [(t, json.loads(s)) for t, s in zip(D['segt'], D['segs'])]


def sim_record(D, th, k0=0, k1=None, fs=50.0, c=None):
    """One open-loop simulation of (u, v, r) from sample k0 (measured velocity) to k1, no re-initialization.
    c: thrust curve (model.thrust), None = stage 1/2 curve."""
    k1 = len(D['t']) if k1 is None else k1
    return simulate(D['nu'][k0:k0 + 1], tau_of(D['mu'][k0:k1], c)[None], th, 1.0 / fs)[0]


def sim_segments(D, th, fs=50.0, c=None):
    ph = phases(D)
    out = []
    for n, (t, j) in enumerate(ph):
        if j['phase'] != 'run':
            continue
        tc = next((q[0] for q in ph[n + 1:] if q[1]['phase'] == 'coast'), t + j['T'])
        k0 = np.searchsorted(D['t'], t)
        k1 = min(np.searchsorted(D['t'], tc + j['coast']), len(D['t']))
        out.append(dict(name=j['name'], t=D['t'][k0:k1], nu=D['nu'][k0:k1], sim=sim_record(D, th, k0, k1, fs, c),
                        T=tc - t))
    return out


def rmse(res):
    e = np.concatenate([r['sim'] - r['nu'] for r in res])
    return np.sqrt((e ** 2).mean(0))
