# PlaDyPos model identification

3-DOF Fossen model with 9 parameters (`m11, m22, m33, Xu, Xuu, Yv, Yvv, Nr, Nrr`, positive damping convention)
identified from six experiments in the pool. Run from the `pladypos` package root:

```bash
python3 model_identification/bag_to_csv.py     # bags/exp_*/ (.mcap) -> data/exp_*.csv  (only if the bags change)
python3 model_identification/identify.py       # two-stage identification -> model.json, report.pdf (a few minutes)
python3 model_identification/plot_stages.py    # stage 1 vs stage 2 vs measurements -> stages.pdf
```

| Folder / file | Content |
|---|---|
| `bags/` | raw recordings of the six experiments (ROS 2 bags, .mcap) |
| `data/` | the experiments as CSV: time, pose, body velocities u, v, r, PWM of the four thrusters |
| `model.json` | stage 1 and stage 2 parameters and the RMSE of each experiment |
| `report.pdf`, `stages.pdf` | measured vs simulated velocities |

**Thrust.** The PWM commands are converted to thrust with the Richards curve of `config/thrusters_config.json`.

**Stage 1.** Constrained linear least squares on the equation of motion. Velocities and accelerations from a 2 s
Savitzky-Golay filter; the surge and sway velocities of these experiments lag the thrust by ~300 ms (camera-based
estimate), so `tau_u`, `tau_v` are taken 300 ms earlier.

**Stage 2.** Refinement of the same 9 parameters by nonlinear least squares on the open-loop simulation (u, v, r and
heading), with the same 300 ms lag applied to the simulated u, v. This is the model used by the vehicle:
`config/model_params.json` holds the stage 2 parameters of `model.json`.
