# PlaDyPos model identification

3-DOF Fossen model (FRD body frame, thrusters RF, LF, RB, LB)

```
theta_1 u' - theta_2 v r + (theta_4 + theta_5 |u|) u = T_u
theta_2 v' + theta_1 u r + (theta_6 + theta_7 |v|) v = T_v
theta_3 r' + (theta_2 - theta_1) u v + (theta_8 + theta_9 |r|) r = T_r
tau = B f,   f_i = k+ mu_i |mu_i| (mu_i >= 0),  k- mu_i |mu_i| (mu_i < 0)
```

Stages 1 and 2 use fixed k+ = 8.4925 N, k- = 4.2175 N; stage 3 identifies k+ and k- together with theta.

identified from two open-loop experiments in the pool. Run from the `pladypos` package root:

```bash
ros2 launch pladypos identification.launch.py program:=identification   # ~7 min, in the pool
ros2 launch pladypos identification.launch.py program:=validation       # ~3 min
# copy both output folders to model_identification/bags_v2/identification and bags_v2/validation, then
python3 model_identification/identify.py --bags bags_v2                  # -> model.json, figures, estimation model
python3 model_identification/identify.py --bags bags_v2 --thrust-ref 0.5 1.6   # with a bollard test (1.6 N at 0.5)
```

| Folder / file | Content |
|---|---|
| `bags/identification`, `bags/validation` | recordings (ROS 2 bag .mcap, CSV log, list of segments) |
| `cache/` | the bags as arrays (`extract.py`), rebuilt if missing |
| `model.json` | parameters and thrust curve of stage 3 (final), stages 1 and 2, RMSE of the open-loop simulation |
| `../config/estimation_model.json` | written by `identify.py`: model of the state estimation (`direct_usv_fusion.py`); the controllers keep `model_params.json` and `thrusters_config.json` |
| `identification_full.png`, `validation_full.png` | measured vs one open-loop simulation of the whole record |
| `validation_best60.csv` | best one-minute window of the validation run (paper figure, `smc_full_actuated/tools/plot_identification.py`) |

## Experiments (`src/python_nodes/identification_experiment.py`)

Command patterns with pure generalized forces, exact also when the forward and the reverse thrust differ:
`surge_front` m [1, 1, 0, 0] and `surge_rear` m [0, 0, 1, 1] (one pair: forward curve for one sign of m, reverse
curve for the other), `surge_both` [1, 1, -1, -1], `sway_both` [-1, 1, -1, 1], `yaw_both` [-1, 1, 1, -1].

| segment | excitation, then coast-down with the thrusters off | identifies |
|---|---|---|
| surge x4 | staircases 0.15/0.30/0.50 and -0.20/-0.40/-0.70 with each pair, 3 s per level, along the arena diagonal | forward and reverse thrust, surge mass and damping; coast-down: damping without thrust |
| sway x2 | 0.20/0.45, both signs | sway mass and damping |
| yaw | 0.20, 0.45, 0, -0.20, -0.45 | yaw inertia and damping |
| multisine | surge, sway and yaw at once on disjoint frequencies, 0.05-1.5 Hz, \|mu\| <= 0.9 (0.6 in the Dec 7 runs) | fast dynamics, coupling |

Validation (not used in the fit): surge staircase with a yaw sine, independent random commands |mu| <= 0.4, sway and
yaw chirps 0.05-1.0 Hz. A PD (0.3 m/s) brings the vehicle to the start of each segment; a run ends early if its
predicted stop point gets within 0.7 m of the arena edge.

## Signals (`prep.py`, 50 Hz)

- Camera pose at its arrival time on the vehicle minus 0.10 s (camera delay, from the cross-correlation of the camera
  heading with the integrated gyro); the clocks of the camera server and of the vehicle are not synchronized.
- Heading: integrated gyro, corrected by the camera heading below 0.15 Hz (the gyro bias drifts up to 0.1 rad/s
  within a run); r is its derivative.
- u, v: camera position through a zero-phase 1.5 Hz low-pass, differentiated and rotated to the body frame.
- Commands: zero-order hold of `/usv5/motor_feedback` (applied by the Arduino), or of `/usv5/pwm_out` in older bags.

## Identification

**Stage 1.** Linear least squares with positive parameters on the equation of motion; velocities, accelerations and
commands through the same 2 s Savitzky-Golay filter; the three DOF with the same weight.

**Stage 2.** Output error from stage 1: open-loop simulation of (u, v, r) over 6 s windows (every 2 s) from the
measured initial velocity, driven by the recorded commands.

The thrust gains are fixed: from motion data only ratios are identifiable (scaling all parameters and k+- together
gives the same motion and the same commands from the controller). The coast-downs, which do not depend on the thrust
model, agree with the identified damping/mass ratios (surge 0.12 1/s and 0.90 1/m, sway 0 and 1.5 1/m, yaw 0.56 1/s
and 1.6 1/rad; identified 0.07 / 1.52, 0.11 / 1.49, 0.22 / 1.89).

**Stage 3.** Output error on theta and k+, k- at once (10 parameters, same thrust equation), from stage 2. The motion
fixes only the ratios theta / k, so the fit runs with k+ fixed and everything is then scaled by one absolute reference:
by default min(m11, m22) = 25 kg (mass in air, `--mass`); with a bollard test, `--thrust-ref MU N` (measured thrust of
one thruster at command MU) sets it instead and the masses come out of the fit (a warning if they fall below the mass).

The first runs (Dec 7 2026, `bags/`) reached |mu| = 0.52 forward and 0.76 reverse, along one body axis at a time.
Stage 3 on them plus T1-T3 (Dec 8): k+ 9.76 N, k- 5.19 N (k+/k- 1.88), m11 25.00, m22 25.41; that is the current
`config/estimation_model.json`. The experiments now add:

| block | excitation | identifies |
|---|---|---|
| surge_high, sway_high, yaw_high | staircases 0.60/0.80/1.00 (sway 0.65/0.90, yaw 0.60/0.85), both pairs and signs | thrust curves up to the full command |
| diagonal | one diagonal pair, [0, 1, -1, 0] or [1, 0, 0, -1], 0.30/0.60/0.90, weak heading hold | u and v at once, one thruster forward and one reverse: (m22 - m11) u v, forward vs reverse thrust |
| turn | surge + yaw and sway + yaw, both directions | m11 u r in sway, m22 v r in surge: m11 and m22 separately |

Validation adds random commands |mu| <= 0.9, a diagonal run with a yaw sine and a drifting circle (surge + sway + yaw).
The commands of the fit are those the Arduino applies (`/usv5/motor_feedback`) when the bag has them; both programs
wait for `serial_bridge_node` before the first command.

## Tag size correction (2026-12-08)

The AprilTag side is 0.395 m, not 0.25 m: every camera position (and velocity) recorded before was x0.633. Because the
pose comes from solvePnP, positions scale exactly with the tag size and the heading does not change. Preliminary
model: the Dec 8 runs with the camera x, y multiplied by 0.395/0.25 (caches `cache/bags_v2s_*.npz`, made from
`cache/bags_v2_*.npz`; run `identify.py --bags bags_v2s` with those caches present). It gives the expected scaling
(k+ 11.70 N, k- 7.43 N, quadratic damping /1.58, yaw parameters x1.58) and is the current `config/estimation_model.json`
(PRELIMINARY) and `model.json`. The results with the wrong tag size are in `tag025_v2/`.
The preliminary results (model.json, figures, estimation_model.json) are kept in `prelim_dec8_rescaled/`.

## Two-step identification with the corrected tag (2026-12-08)

Procedure (for the paper, not written there yet):
1. Tag fixed (0.395 m) in rawfie, camera height 5.1 -> 8.06 m (same x0.395/0.25 factor, only the published z),
   pool corners re-measured with the joystick (`experimental_tools/config/experiments.yaml`).
2. The EKF ran with the PRELIMINARY estimation model (Dec 8 runs rescaled x1.58).
3. **Run 1** `bags/identification_20261208_193646` (identification program, 452 s, camera 25.2 Hz, no gaps > 0.25 s,
   |u| 0.64, |v| 0.74 m/s, |r| 2.0 rad/s, full command range). The fit uses the raw camera pose, so it does not depend
   on the EKF model; the EKF only closes the repositioning loop between segments.
   `python3 model_identification/identify.py --id bags/identification_20261208_193646 --val-cache bags_v2s_validation --val-label validation_dec8_rescaled`
   (no validation run yet: the rescaled Dec 8 validation is used as the hold-out check).
4. Its estimation fit (power-law thrust, not physical) is the new `config/estimation_model.json` used by the EKF.
5. **Run 2**: identification + validation with this EKF -> definitive physical model for the controllers.

Results of run 1 (stage 3, m11 fixed at 25 kg, f = k±mu|mu|):

| | m11 | m22 | m33 | Xu | Xuu | Yv | Yvv | Nr | Nrr | k+ | k- |
|---|---|---|---|---|---|---|---|---|---|---|---|
| run 1 | 25 | 25.55 | 1.597 | 0.892 | 37.31 | 2.333 | 33.04 | 0.782 | 2.224 | 11.84 | 7.70 |
| preliminary (x1.58) | 25 | 25.70 | 1.416 | 2.243 | 34.37 | 3.498 | 33.58 | 0.597 | 2.349 | 11.70 | 7.43 |

Open-loop RMSE u / v / r [m/s, m/s, rad/s]:

| model | run 1 (fit) | Dec 8 validation rescaled |
|---|---|---|
| physical, run 1 | 0.053 / 0.056 / 0.082 | 0.077 / 0.064 / 0.154 |
| physical, preliminary | 0.055 / 0.058 / 0.082 | 0.073 / 0.066 / 0.154 |
| EKF (power law), run 1 | 0.050 / 0.051 / 0.065 | 0.069 / 0.063 / 0.117 |
| EKF (power law), preliminary | 0.049 / 0.053 / 0.064 | — |

EKF model of run 1: m22 25.236, m33 1.5204, Xu 5.695, Xuu 16.197, Yv 5.402, Yvv 20.040, Nr 1.092, Nrr 1.413,
thrust k+ 7.529 mu^1.3015, k- 5.487 mu^1.4921. The new run confirms the rescaled model: thrust gains within 4 %,
quadratic damping within 9 %, the preliminary models fit the new run almost as well as its own fit. The linear
damping terms (Xu, Yv) are the least determined (they trade with the quadratic ones).
Script change: `identify.py` takes `--id`, `--val`, `--val-cache`, `--val-label`, `--no-val`.

### Run 2: definitive model (2026-12-08)

`python3 model_identification/identify.py --id bags/identification_20261208_195225 --val bags/validation_20261208_200057`
(identification 457 s, validation 162 s, camera gaps > 0.25 s 0.56 % / 0.25 %). Run 1 and its EKF model are kept in
`run1_ekf/`; the estimation fit of run 2 is in `estimation_model_run2.json` and is NOT deployed (the EKF keeps run 1).

| | m11 | m22 | m33 | Xu | Xuu | Yv | Yvv | Nr | Nrr | k+ | k- |
|---|---|---|---|---|---|---|---|---|---|---|---|
| run 2 (definitive) | 25 | 25.56 | 1.394 | 1.507 | 37.08 | 2.685 | 33.55 | 0.453 | 2.532 | 11.96 | 7.72 |
| run 1 | 25 | 25.55 | 1.597 | 0.892 | 37.31 | 2.333 | 33.04 | 0.782 | 2.224 | 11.84 | 7.70 |
| tag 0.25 m (wrong scale) | 25 | 26.27 | 0.909 | 2.091 | 55.79 | 3.621 | 53.63 | 0.385 | 1.504 | 7.54 | 4.76 |

Open-loop RMSE u / v / r: identification 0.052 / 0.055 / 0.081 (segments 0.053 / 0.057 / 0.079), validation full
record 0.065 / 0.060 / 0.126, best minute of the validation 0.028 / 0.038 / 0.119 (from 68 s). Thrust gains and
quadratic damping repeat within 1-2 % between runs 1 and 2; the linear terms and m33 are the least determined.
Propagated to pladypos/config/{model_params,thrusters_config}.json, smc_full_actuated/{model_params,thrusters_config}.json,
smc_controller.py, sta_sim.py (KP, KN), full_actuated_flatness_planning/src/usv_model.hpp (PAR_A, K_POS, K_NEG),
experimental_tools/usv.py, gcs_error_control_plotter.py, control_example.py (thrust only).

## Joystick run and joint identification (2026-12-08)

T1 with the definitive model worked, but in go-to-start the real boat is faster than the model: the programmed runs
reach only |u| 0.66, |v| 0.74 m/s, so the high-speed damping is extrapolated. Extra run driven by hand from the GCS
(`teleop.launch.py`), recorded on the boat: `ros2 launch pladypos identification.launch.py program:=joystick`
(bag only, same topics; the fit uses the commands applied by the Arduino, /usv5/motor_feedback, so the joystick
commands sent through Zenoh need not arrive in the bag). Joint fit: `identify.py --id <identification> <joystick>
--val <validation>`: the runs are concatenated with 2 s guards at the junctions (no 6 s window and no stage-1 filter
crosses them) and the RMSE is reported per run (`segments` only for programmed runs).

Joystick run `bags/joystick_20261208_205952` (134 s, 99 s with some |mu| > 0.9, camera gaps 3.5 %). The run-2 model
at the top 10 % speeds of this run: u x1.18, v x0.82, r x1.24 of the measured (too fast in surge and yaw, too slow in
sway). Joint physical fit (identification run 2 + joystick; results in `joint_joystick/`; ADOPTED as the physical model on 2026-12-08):
m22 25.07, m33 1.795, Xu 0 (bound), Xuu 61.7, Yv 4.22, Yvv 35.7, Nr 1.09, Nrr 2.81, k+ 11.19, k- 7.85; RMSE u/v/r
validation 0.054 / 0.059 / 0.125 (run 2: 0.065 / 0.060 / 0.126), joystick 0.095 / 0.099 / 0.232 (run 2: 0.137 /
0.159 / 0.368), programmed identification 0.070 / 0.056 / 0.113 (run 2: 0.052 / 0.055 / 0.081); at the top speeds
u x0.94, v x0.96, r x1.09.

EKF model (estimation fit, power law) on the three runs together (identification + joystick + validation, no hold-out:
the estimation model only has to approximate the motion), `ekf_all_runs/`, now `config/estimation_model.json`:
m22 25.49, m33 1.677, Xu 3.848, Xuu 40.58, Yv 6.884, Yvv 25.32, Nr 1.508, Nrr 1.885, k+ 8.486 mu^1.216,
k- 6.104 mu^1.482; RMSE identification 0.065 / 0.053 / 0.081, joystick 0.082 / 0.100 / 0.176, validation 0.048 /
0.046 / 0.085. The previously deployed one (run 1) is `run1_ekf/estimation_model_deployed_before_joint.json`.
`python3 model_identification/identify.py --id bags/identification_20261208_195225 bags/joystick_20261208_205952 bags/validation_20261208_200057 --no-val`

**Adopted:** the joint physical model is now `model.json` (with `validation_full.png`, `validation_best60.csv`) and is
propagated to the same files as run 2 (the run-2 outputs are in `run2_only/`). The STA gains of experiments.yaml are
unchanged (their conversion depends only on the tag scale); replay with the joint model: T1-T3 0.8-1.5 cm with 132 ms
delay and 1.1 N, 1.6-2.6 cm with 20 % less damping, |mu| <= 0.64; sc plans 52.9-55 s, peak 0.53 m/s, 16.7 cm hull
clearance.
