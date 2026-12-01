# PlaDyPos: ROS 2 update and model identification

This repository updates the software of the **PlaDyPos USV** to ROS 2 (Jazzy, Ubuntu 24.04) and identifies its dynamic
model from pool experiments. It provides two things:

1. **ROS 2 software of the vehicle.** Thruster and radio interface (Arduino), IMU, visual localization in the pool
   (overhead camera and AprilTag, fused with the IMU), joystick teleoperation and communication through Zenoh, together
   with an example controller that shows how to command the vehicle.
2. **Model identification.** The 3-DOF Fossen model (9 parameters) identified from pool experiments in two stages
   (linear least squares, then a nonlinear refinement on the simulated response), with the data, the scripts and the
   identified parameters ready to use in `config/`.

- **Step-by-step operation in the pool:** [USER_GUIDE.md](USER_GUIDE.md) (Spanish)
- **Firmware, calibration, thruster order and radio channels:** [docs/hardware.md](docs/hardware.md)

## Install and build

```bash
sudo apt install -y ros-dev-tools python3-opencv python3-yaml python3-numpy python3-serial libboost-all-dev \
  ros-jazzy-cv-bridge ros-jazzy-image-transport ros-jazzy-camera-info-manager \
  ros-jazzy-imu-filter-madgwick ros-jazzy-joy ros-jazzy-tf2-ros
cd ~/ros2_ws && colcon build --packages-select pladypos && source install/setup.bash
```

## Launch files

| Launch | Runs on | Starts |
|---|---|---|
| `core.launch.py` | boat | Arduino bridge (thrusters, radio), IMU driver and Madgwick filter |
| `teleop.launch.py` | laptop | joystick and thruster mixer (manual control) |
| `gcs.launch.py` | laptop | RViz (`config/pool.rviz`) and the camera → odom transform |
| `control_example.launch.py` | boat | example controller (figure eight) |
| `start_all_cameras.launch.py` | camera server | camera, AprilTag pose, camera–IMU fusion (`/usv5/odometry/filtered`) and Zenoh; deployed with `scripts/deploy_to_server.sh` |

## Package layout

| Folder | Content |
|---|---|
| `config/` | `model_params.json` (dynamic model), `thrusters_config.json` (thrust curve and geometry), RViz, Zenoh and EKF settings |
| `src/python_nodes/` | ROS 2 nodes; `extras/` calibration tools |
| `model_identification/` | pool experiments and the identification of the model ([README](model_identification/README.md)) |
| `arduino/` | firmware of the Arduino Micro |
| `scripts/`, `bin/` | Zenoh clients, deployment to the camera server, Zenoh bridge |

## Dynamic model and example controller

The 3-DOF Fossen model (9 parameters) is in `config/model_params.json` and the thrust curve of the thrusters (normalized
command → Newtons) in `config/thrusters_config.json`. `control_example.py` is an inverse-dynamics trajectory-tracking
controller included as an example of how to use the model, the thruster allocation and the PWM interface.

---

Platform designed by LABUST ([PlaDyFleet](https://pladyfleet.fer.hr/pladyfleet/pladypos)); ROS 2 package developed at
DFKI.
