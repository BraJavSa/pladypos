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

## New experiments (Dec 2026): thrust curve at low commands, low and high frequency

**Why.** The six experiments above use the joystick at full command (|mu| = 1) and the thrust curve is fixed. The
controller works at |mu| ~ 0.1-0.4; in T1 (experimental_tools) its integral term cancelled 69-83 % of the damping
feedforward in every axis. Thrust and damping cannot be separated with full-command data and a fixed curve. The new
experiments cover |mu| <= 0.7; the six old ones keep covering |mu| = 1.

**Run** (vehicle in the water; camera and the current `direct_usv_fusion.py` on rawfie, which publishes the raw tag
pose on `/usv5/camera_pose`, a topic Zenoh bridges, unlike `/usv5/visual_odom`):

```bash
ros2 launch pladypos identification.launch.py program:=identification   # ~3.5 min
ros2 launch pladypos identification.launch.py program:=validation       # ~2 min
```

Output in `~/experiments/<program>_<date>/`: bag (`/usv5/camera_pose`, IMU, `/usv5/pwm_out`, filtered odometry,
`/usv5/ident/segment`), `<program>_log.csv`, `<program>_segments.json`. Copy the folders to `bags_v2/`.

**Design** (`src/python_nodes/identification_experiment.py`). Command patterns with pure generalized forces (order
RF, LF, RB, LB), exact also when the forward and the reverse thrust differ:

| pattern | mu | force |
|---|---|---|
| `surge_front` | m [1, 1, 0, 0] | m > 0: +x with the forward curve f(+m); m < 0: -x with the reverse curve f(-m) |
| `surge_rear` | m [0, 0, 1, 1] | m > 0: -x with f(+m); m < 0: +x with f(-m) |
| `surge_both`, `sway_both`, `yaw_both` | m [1, 1, -1, -1], m [-1, 1, -1, 1], m [-1, 1, 1, -1] | +x, +y, +r |

| segment | excitation (then coast-down, thrusters at zero, 4-6 s) | identifies |
|---|---|---|
| surge x4 | staircases 0.15/0.30/0.50 and -0.20/-0.40/-0.70, front and rear pair, 4 s per level, along the diagonal, back and forth | thrust curve per direction and pair; coast-down: damping alone |
| sway x2 | 0.20/0.45, both signs, body y along the diagonal | m22, sway damping |
| yaw | 0.20, 0.45, coast, -0.20, -0.45 | m33, yaw damping |
| multisine | 60 s, surge, sway and yaw at once on disjoint frequencies 0.05-1.5 Hz, \|mu\| <= 0.6 | inertia, thruster lag, dead-zone crossings, coupling |

Validation (other signals): surge staircase 0.25/0.40 + yaw sine, 45 s of independent random commands |mu| <= 0.4
(the T1 range), sway + yaw chirps 0.05-1.0 Hz.

A run starts where the previous one ended when the diagonal leaves 3 m ahead (otherwise a PD at 0.3 m/s moves the
vehicle); it ends when the predicted stop point (position + 3 s of velocity) gets within 0.7 m of the arena edge, so
the coast-down still fits. Tested in closed-loop simulation with the identified damping and with 27 % of it:
identification 3.1-3.5 min, validation 1.6-1.9 min, closest approach to the arena edge 0.79 m.

**Identification with these data (to do):** raw camera pose (estimate its delay) and gyro, never
`/usv5/odometry/filtered`; output-error fit of the 9 Fossen parameters together with a monotone thrust curve per
direction (piecewise linear at the levels), using the old full-command experiments as well; validation by open-loop
simulation of the validation runs.
