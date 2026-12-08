"""Identification of the 3-DOF model of PlaDyPos (run from the pladypos package root):

  python3 model_identification/identify.py

  python3 model_identification/identify.py --thrust-ref 0.5 1.6       # bollard test: 1.6 N at mu = 0.5
  python3 model_identification/identify.py --bags bags_v2              # other folder of bags
  python3 model_identification/identify.py --id bags/identification_20261208_193646 \
      --val-cache bags_v2s_validation --val-label validation_dec8_rescaled      # any folder, other validation
  python3 model_identification/identify.py --id bags/identification_20261208_195225 bags/joystick_<date> \
      --val bags/validation_20261208_200057      # joint identification: several runs fitted together

Data: <bags>/identification and <bags>/validation, recorded with launch/identification.launch.py (raw camera pose
/usv5/camera_pose, gyro /usv5/imu/data, applied commands /usv5/motor_feedback or else /usv5/pwm_out).
Stage 1: linear least squares on the equation of motion, thrust f = k+- mu|mu| with the fixed gains of model.py;
stage 2: output error from stage 1, same thrust; stage 3: output error on theta and k+, k- together (same thrust
equation), scale fixed by min(m11, m22) = --mass (or by --thrust-ref). Identification run only.
Outputs: model.json (all stages; 'parameters' and 'thrust' = stage 3, RMSE), config/estimation_model.json (model of the
state estimation, direct_usv_fusion.py: the best approximation, stage 3 with free thrust exponents, not physical), validation_best60.csv (best one-minute open-loop window of the validation run,
used by the paper figure), validation_full.png, identification_full.png. The controllers (model_params.json,
thrusters_config.json) are not changed.
"""
import argparse
import json
import subprocess
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from model import NAMES, PAPER                       # noqa: E402
from prep import prep, FS                            # noqa: E402
from stage1 import stage1                            # noqa: E402
from stage2 import stage2                            # noqa: E402
from stage3 import stage3, estimation_fit            # noqa: E402
import validate as V                                 # noqa: E402
import plots                                         # noqa: E402


def load(name, bags='bags'):
    npz = HERE / 'cache' / (f'{name}.npz' if bags == 'bags' else f'{bags}_{name}.npz')
    if not npz.exists():
        npz.parent.mkdir(exist_ok=True)
        subprocess.run([sys.executable, str(HERE / 'extract.py'), str(HERE / bags / name), str(npz)], check=True)
    return prep(npz)


def load_dir(folder):
    """A recorded run folder (relative to model_identification/); cached as cache/<folder name>.npz."""
    npz = HERE / 'cache' / f'{Path(folder).name}.npz'
    if not npz.exists():
        npz.parent.mkdir(exist_ok=True)
        subprocess.run([sys.executable, str(HERE / 'extract.py'), str(HERE / folder), str(npz)], check=True)
    return prep(npz)


def merge(Ds, guard=2.0):
    """Several runs as one record for the fit: the time axis is continued and the first and last `guard` seconds of
    each run are marked as gaps, so no 6 s window and no 2 s Savitzky-Golay filter of stage 1 crosses a junction."""
    if len(Ds) == 1:
        return Ds[0]
    g = int(guard * FS); out = {k: [] for k in ('t', 'mu', 'nu', 'eta', 'gap')}; t0 = 0.0
    for D in Ds:
        gap = D['gap'].copy(); gap[:g] = True; gap[-g:] = True
        out['t'].append(D['t'] - D['t'][0] + t0); t0 = out['t'][-1][-1] + 1.0 / FS
        for k in ('mu', 'nu', 'eta'):
            out[k].append(D[k])
        out['gap'].append(gap)
    M = {k: np.concatenate(v) for k, v in out.items()}
    M['segt'], M['segs'] = np.array([]), np.array([])
    return M


def best_window(D, th, c, L=60.0, step=1.0):
    """Start of the L-second window of D whose single open-loop simulation has the smallest normalized error."""
    n, s = int(L * FS), int(step * FS)
    sc = D['nu'].std(0)
    best = None
    for k0 in range(0, len(D['t']) - n, s):
        sim = V.sim_record(D, th, k0, k0 + n, c=c)
        e = np.sqrt((((sim - D['nu'][k0:k0 + n]) / sc) ** 2).mean())
        if best is None or e < best[0]:
            best = (e, k0)
    return best[1], n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bags', default='bags', help='folder with identification/ and validation/')
    ap.add_argument('--id', nargs='+', default=[], help='identification run folder(s) (instead of <bags>/identification); '
                    'several folders are fitted together')
    ap.add_argument('--val', default='', help='validation run folder (instead of <bags>/validation)')
    ap.add_argument('--val-cache', default='', help='validation from an existing cache/<name>.npz')
    ap.add_argument('--val-label', default='validation', help='name of the validation outputs (figure, RMSE key)')
    ap.add_argument('--no-val', action='store_true', help='identification only')
    ap.add_argument('--mass', type=float, default=25.0, help='mass in air [kg]: lower bound of m11 and m22')
    ap.add_argument('--thrust-ref', type=float, nargs=2, metavar=('MU', 'N'),
                    help='measured thrust of one thruster at command MU (fixes the scale instead of --mass)')
    a = ap.parse_args()
    runs = {Path(f).name: load_dir(f) for f in a.id} if a.id else {'identification': load('identification', a.bags)}
    Did = merge(list(runs.values()))
    if a.no_val:
        Dval = None
    elif a.val_cache:
        Dval = prep(HERE / 'cache' / f'{a.val_cache}.npz')
    else:
        Dval = load_dir(a.val) if a.val else load('validation', a.bags)
    VL = a.val_label
    src = ' + '.join(a.id) if a.id else f'{a.bags}/identification'
    m = ~Did['gap']
    th1 = stage1(Did['nu'][m], Did['mu'][m], 1.0 / FS)
    th2 = stage2(Did, th1)
    th, c = stage3(Did, th2, a.mass, tuple(a.thrust_ref) if a.thrust_ref else None)
    rnd = lambda d: {k: round(float(v), 4) for k, v in d.items()}
    rep = dict(thrust=dict(model='f = k_pos mu|mu| (mu >= 0), k_neg mu|mu| (mu < 0)', **rnd(c)),
               parameters=dict(zip(NAMES, np.round(th, 4).tolist())),
               scale=(f'thrust reference {a.thrust_ref[1]} N at mu = {a.thrust_ref[0]}' if a.thrust_ref
                      else f'min(m11, m22) = {a.mass} kg (mass in air)'),
               stage1=dict(zip(NAMES, np.round(th1, 4).tolist())),
               stage2=dict(zip(NAMES, np.round(th2, 4).tolist())), stage2_thrust=rnd(PAPER))
    if min(th[0], th[1]) < a.mass - 1e-6:
        print(f'WARNING: m11 or m22 below the mass in air ({a.mass} kg): check the thrust reference')
    rep['identification_runs'] = list(runs)
    named = [('identification', D) for D in runs.values()] if len(runs) == 1 else \
        list(runs.items())
    for name, D in named + [(VL, Dval)]:
        if D is None:
            continue
        full = V.sim_record(D, th, c=c)
        sg = V.sim_segments(D, th, c=c) if len(D['segs']) else []
        rep[f'rmse_{name}'] = dict(
            segments=dict(zip('uvr', V.rmse(sg).round(4).tolist())) if sg else None,
            full_record=dict(zip('uvr', np.sqrt(((full - D['nu']) ** 2).mean(0)).round(4).tolist())),
            stage2_full_record=dict(zip('uvr', np.sqrt(((V.sim_record(D, th2) - D['nu']) ** 2).mean(0)).round(4).tolist())))
        plots.fig_full(D, th, full, HERE / f'{name}_full.png', f'{name.capitalize()} experiment, full record (stage 3)')
    if Dval is not None and VL == 'validation':     # paper figure only from a real validation run
      k0, n = best_window(Dval, th, c)
      sim = V.sim_record(Dval, th, k0, k0 + n, c=c)
      t = Dval['t'][k0:k0 + n] - Dval['t'][k0]
      np.savetxt(HERE / 'validation_best60.csv', np.c_[t, Dval['nu'][k0:k0 + n], sim, Dval['mu'][k0:k0 + n]],
                 delimiter=',', fmt='%.5f', header='t,u,v,r,u_sim,v_sim,r_sim,mu_RF,mu_LF,mu_RB,mu_LB', comments='')
      rep['rmse_validation']['best60'] = dict(
          start_s=round(float(Dval['t'][k0] - Dval['t'][0]), 2),
          **dict(zip('uvr', np.sqrt(((sim - Dval['nu'][k0:k0 + n]) ** 2).mean(0)).round(4).tolist())))
    (HERE / 'model.json').write_text(json.dumps(rep, indent=1))
    th_e, c_e = estimation_fit(Did, th, c)
    rep['estimation'] = dict(parameters=dict(zip(NAMES, np.round(th_e, 4).tolist())), thrust=rnd(c_e))
    for name, D in named:
        rep['estimation'][f'rmse_{name}_full_record'] = dict(zip('uvr', np.sqrt(((V.sim_record(D, th_e, c=c_e) - D['nu']) ** 2).mean(0)).round(4).tolist()))
    if Dval is not None:
        rep['estimation'][f'rmse_{VL}_full_record'] = dict(zip('uvr', np.sqrt(((V.sim_record(Dval, th_e, c=c_e) - Dval['nu']) ** 2).mean(0)).round(4).tolist()))
    (HERE / 'model.json').write_text(json.dumps(rep, indent=1))
    est = dict(description='model used ONLY by the state estimation (direct_usv_fusion.py): best approximation of the motion '
                           '(stage 3 with free thrust exponents), not the physical model; the controllers keep '
                           'model_params.json and thrusters_config.json',
               source=f'model_identification/identify.py estimation fit, identification {src}, scale: {rep["scale"]}',
               parameters=rep['estimation']['parameters'],
               thrust_model=dict(type='power', description='f = k_pos mu^p_pos (mu >= 0), -k_neg |mu|^p_neg (mu < 0); p = 2 is k mu|mu|',
                                 **rnd(c_e)))
    (HERE.parent / 'config' / 'estimation_model.json').write_text(json.dumps(est, indent=1) + '\n')
    print(json.dumps(rep, indent=1))


if __name__ == '__main__':
    main()
