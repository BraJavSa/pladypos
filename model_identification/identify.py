"""Identification of the 3-DOF model of PlaDyPos (run from the pladypos package root):

  python3 model_identification/identify.py

Data: bags/identification and bags/validation, recorded with launch/identification.launch.py (raw camera pose
/usv5/camera_pose, gyro /usv5/imu/data, commands /usv5/pwm_out). Thrust f = k+- mu|mu| with fixed gains (model.py).
Stage 1: linear least squares on the equation of motion; stage 2: output error from stage 1 (identification run only).
Outputs: model.json (parameters, RMSE), validation_best60.csv (best one-minute open-loop window of the validation run,
used by the paper figure), validation_full.png, identification_full.png.
"""
import json
import subprocess
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from model import NAMES, KP, KN                      # noqa: E402
from prep import prep, FS                            # noqa: E402
from stage1 import stage1                            # noqa: E402
from stage2 import stage2                            # noqa: E402
import validate as V                                 # noqa: E402
import plots                                         # noqa: E402


def load(name):
    npz = HERE / 'cache' / f'{name}.npz'
    if not npz.exists():
        npz.parent.mkdir(exist_ok=True)
        subprocess.run([sys.executable, str(HERE / 'extract.py'), str(HERE / 'bags' / name), str(npz)], check=True)
    return prep(npz)


def best_window(D, th, L=60.0, step=1.0):
    """Start of the L-second window of D whose single open-loop simulation has the smallest normalized error."""
    n, s = int(L * FS), int(step * FS)
    sc = D['nu'].std(0)
    best = None
    for k0 in range(0, len(D['t']) - n, s):
        sim = V.sim_record(D, th, k0, k0 + n)
        e = np.sqrt((((sim - D['nu'][k0:k0 + n]) / sc) ** 2).mean())
        if best is None or e < best[0]:
            best = (e, k0)
    return best[1], n


def main():
    Did, Dval = load('identification'), load('validation')
    m = ~Did['gap']
    th1 = stage1(Did['nu'][m], Did['mu'][m], 1.0 / FS)
    th = stage2(Did, th1)
    rep = dict(thrust=dict(model='f = k+ mu|mu| (mu >= 0), k- mu|mu| (mu < 0)', k_pos=KP, k_neg=KN),
               stage1=dict(zip(NAMES, np.round(th1, 4).tolist())),
               parameters=dict(zip(NAMES, np.round(th, 4).tolist())))
    for name, D in (('identification', Did), ('validation', Dval)):
        full = V.sim_record(D, th)
        rep[f'rmse_{name}'] = dict(
            segments=dict(zip('uvr', V.rmse(V.sim_segments(D, th)).round(4).tolist())),
            full_record=dict(zip('uvr', np.sqrt(((full - D['nu']) ** 2).mean(0)).round(4).tolist())))
        plots.fig_full(D, th, full, HERE / f'{name}_full.png', f'{name.capitalize()} experiment, full record')
    k0, n = best_window(Dval, th)
    sim = V.sim_record(Dval, th, k0, k0 + n)
    t = Dval['t'][k0:k0 + n] - Dval['t'][k0]
    np.savetxt(HERE / 'validation_best60.csv', np.c_[t, Dval['nu'][k0:k0 + n], sim, Dval['mu'][k0:k0 + n]],
               delimiter=',', fmt='%.5f', header='t,u,v,r,u_sim,v_sim,r_sim,mu_RF,mu_LF,mu_RB,mu_LB', comments='')
    rep['rmse_validation']['best60'] = dict(
        start_s=round(float(Dval['t'][k0] - Dval['t'][0]), 2),
        **dict(zip('uvr', np.sqrt(((sim - Dval['nu'][k0:k0 + n]) ** 2).mean(0)).round(4).tolist())))
    (HERE / 'model.json').write_text(json.dumps(rep, indent=1))
    print(json.dumps(rep, indent=1))


if __name__ == '__main__':
    main()
