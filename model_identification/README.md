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
