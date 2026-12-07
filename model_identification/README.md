# PlaDyPos model identification

3-DOF Fossen model (FRD body frame, thrusters RF, LF, RB, LB)

```
theta_1 u' - theta_2 v r + (theta_4 + theta_5 |u|) u = T_u
theta_2 v' + theta_1 u r + (theta_6 + theta_7 |v|) v = T_v
theta_3 r' + (theta_2 - theta_1) u v + (theta_8 + theta_9 |r|) r = T_r
tau = B f,   f_i = k+ mu_i |mu_i| (mu_i >= 0),  k- mu_i |mu_i| (mu_i < 0),   k+ = 8.4925 N, k- = 4.2175 N (fixed)
```

identified from two open-loop experiments in the pool. Run from the `pladypos` package root:

```bash
ros2 launch pladypos identification.launch.py program:=identification   # ~3.5 min, in the pool
ros2 launch pladypos identification.launch.py program:=validation       # ~2 min
python3 model_identification/identify.py                                 # -> model.json, figures (~1 min)
```

| Folder / file | Content |
|---|---|
| `bags/identification`, `bags/validation` | recordings (ROS 2 bag .mcap, CSV log, list of segments) |
| `cache/` | the bags as arrays (`extract.py`), rebuilt if missing |
| `model.json` | stage 1 and stage 2 parameters, RMSE of the open-loop simulation |
| `identification_full.png`, `validation_full.png` | measured vs one open-loop simulation of the whole record |
| `validation_best60.csv` | best one-minute window of the validation run (paper figure, `smc_full_actuated/tools/plot_identification.py`) |

## Experiments (`src/python_nodes/identification_experiment.py`)

Command patterns with pure generalized forces, exact also when the forward and the reverse thrust differ:
`surge_front` m [1, 1, 0, 0] and `surge_rear` m [0, 0, 1, 1] (one pair: forward curve for one sign of m, reverse
curve for the other), `surge_both` [1, 1, -1, -1], `sway_both` [-1, 1, -1, 1], `yaw_both` [-1, 1, 1, -1].

| segment | excitation, then coast-down with the thrusters off | identifies |
|---|---|---|
| surge x4 | staircases 0.15/0.30/0.50 and -0.20/-0.40/-0.70 with each pair, 4 s per level, along the arena diagonal | forward and reverse thrust, surge mass and damping; coast-down: damping without thrust |
| sway x2 | 0.20/0.45, both signs | sway mass and damping |
| yaw | 0.20, 0.45, 0, -0.20, -0.45 | yaw inertia and damping |
| multisine | surge, sway and yaw at once on disjoint frequencies, 0.05-1.5 Hz, \|mu\| <= 0.6 | fast dynamics, coupling |

Validation (not used in the fit): surge staircase with a yaw sine, independent random commands |mu| <= 0.4, sway and
yaw chirps 0.05-1.0 Hz. A PD (0.3 m/s) brings the vehicle to the start of each segment; a run ends early if its
predicted stop point gets within 0.7 m of the arena edge.

## Signals (`prep.py`, 50 Hz)

- Camera pose at its arrival time on the vehicle minus 0.10 s (camera delay, from the cross-correlation of the camera
  heading with the integrated gyro); the clocks of the camera server and of the vehicle are not synchronized.
- Heading: integrated gyro, corrected by the camera heading below 0.15 Hz (the gyro bias drifts up to 0.1 rad/s
  within a run); r is its derivative.
- u, v: camera position through a zero-phase 1.5 Hz low-pass, differentiated and rotated to the body frame.
- Commands: zero-order hold of `/usv5/pwm_out`.

## Identification

**Stage 1.** Linear least squares with positive parameters on the equation of motion; velocities, accelerations and
commands through the same 2 s Savitzky-Golay filter; the three DOF with the same weight.

**Stage 2.** Output error from stage 1: open-loop simulation of (u, v, r) over 6 s windows (every 2 s) from the
measured initial velocity, driven by the recorded commands.

The thrust gains are fixed: from motion data only ratios are identifiable (scaling all parameters and k+- together
gives the same motion and the same commands from the controller). The coast-downs, which do not depend on the thrust
model, agree with the identified damping/mass ratios (surge 0.12 1/s and 0.90 1/m, sway 0 and 1.5 1/m, yaw 0.56 1/s
and 1.6 1/rad; identified 0.07 / 1.52, 0.11 / 1.49, 0.22 / 1.89).

Range: the experiments cover |mu| <= 0.7. Above |mu| ~ 0.6 (full command) the vehicle produces less thrust than
k+- mu|mu| with this damping (yaw rate twice the measured one at |mu| = 0.74 in the validation repositioning).
