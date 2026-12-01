# PlaDyPos model identification

3-DOF Fossen model with 9 parameters (`m11, m22, m33, Xu, Xuu, Yv, Yvv, Nr, Nrr`, positive damping convention) identified
from the six experiments in `../processed_data/exp_*.csv`. Run from the `pladypos` package root, in this order:

| Step | Script | Output |
|---|---|---|
| 1. Thrust curve | `thrust_curve.py` | `thrust_curve.json`, `thrust_curve.pdf` |
| 2. Identification (two stages) | `identify.py` | `model.json`, `report.pdf` |
| 3. Stage 1 vs stage 2 vs measurements | `plot_stages.py` | `stages.pdf`, `stages.png` |

```bash
python3 experiments/identification/thrust_curve.py
python3 experiments/identification/identify.py      # a few minutes
python3 experiments/identification/plot_stages.py
```

**Thrust curve.** Quadratic thruster model `F = K n|n|` with the per-thruster gains of Table I (T1..T4), averaged over the
four thrusters (`K+ = 8.49`, `K- = -4.22`, reverse thrust `K- n^2`), fitted with the asymmetric Richards curve used by the
controllers (command `mu = (PWM - 1500) / 400`). Maximum thrust +8.35 N / -4.18 N.

**Stage 1.** Constrained linear least squares on the equation of motion. Velocities and accelerations from a 2 s
Savitzky-Golay filter (`SG_WIN`); the surge and sway velocities of these experiments lag the thrust by ~300 ms
(camera-based estimate, `UV_LAG`), so `tau_u`, `tau_v` are taken 300 ms earlier.

**Stage 2.** Refinement of the same 9 parameters by nonlinear least squares on the open-loop simulation (u, v, r and
heading), with the same 300 ms lag applied to the simulated u, v. This is the model used by the vehicle.

**Using the result.** `config/model_params.json` holds the stage 2 parameters of `model.json` and
`config/thrusters_config.json` the curve of `thrust_curve.json`; the controllers and simulations read them from there.
