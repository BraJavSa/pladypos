#!/usr/bin/env python3
"""
direct_usv_fusion.py
6-State Fossen Model-Based Extended Kalman Filter (EKF) for PlaDyPos USV on the server (rawfie).

Convention: NED inertial frame (+x North, +y East, +z Down) / FRD body frame (+x Forward, +y Right, +z Down).
State vector: x = [x, y, psi, u, v, r]^T

Architecture:
1. Prediction (30 Hz + on every measurement with exact dt):
   - Propagates pose and body velocities using the identified 9-parameter 3-DOF Fossen model
     (M * nu_dot + C(nu)*nu + D(nu)*nu = tau) driven by the real thruster commands (/usv5/pwm_out)
     mapped through the thrust model f = k+- mu|mu| and the FRD allocation matrix B.
   - Camera lost: keeps predicting with the model, the commands and the gyro (dead reckoning) and keeps publishing
     for up to visual_timeout_sec (offline replay of T1/T2: 2-5 cm after 2 s, 5-9 cm after 3 s); after that it stops
     publishing (the controller stops the thrusters) and re-initializes at the next tag detection.
2. Measurement Updates:
   - /usv5/imu/data (100 Hz): updates yaw rate r. Samples that are not physical (accelerometer far from gravity on
     +-z, large roll/pitch rates; T3 Dec 2026: corrupted IMU stream for a whole run) are ignored.
   - /usv5/visual_odom (25 Hz, AprilTag): updates [x, y, psi] in NED/FRD with Joseph-form EKF update
     and innovation outlier gating.
3. Outputs:
   - /usv5/odometry/filtered at a fixed rate (publish_rate, 50 Hz), planar: the orientation is the yaw only (the
     roll/pitch of the IMU filter wandered by 10-15 deg and made the vehicle shake in RViz)
   - TF: odom -> usv5_odom (same pose)
"""

import json
import math
from collections import deque
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32MultiArray
from geometry_msgs.msg import PoseStamped, TransformStamped
from tf2_ros import TransformBroadcaster


# 3-DOF Fossen model of the state estimation: config/estimation_model.json (best approximation, Dec 2026), the same values
# are the defaults. Only the estimation uses it; the controllers keep model_params.json and thrusters_config.json.
DEFAULT_MODEL = {
    'm11': 25.7037, 'm22': 25.0214, 'm33': 1.1027,
    'Xu': 4.1812, 'Xuu': 34.3353,
    'Yv': 4.9463, 'Yvv': 30.5462,
    'Nr': 0.8362, 'Nrr': 0.8444,
}

# Thrust of each thruster f = k_pos mu^p_pos (mu >= 0), -k_neg |mu|^p_neg (mu < 0): best approximation for the
# estimation (the physical model of the controllers and the paper is k mu|mu|, p = 2)
DEFAULT_THRUST = {'k_pos': 3.9808, 'p_pos': 1.1872, 'k_neg': 2.9954, 'p_neg': 1.288}

# FRD thruster geometry: RF, LF, RB, LB (Arduino channels 1..4)
DEFAULT_THR_FRD = [
    (0.325,  0.325,  -45.0),
    (0.325, -0.325,   45.0),
    (-0.325, 0.325, -135.0),
    (-0.325, -0.325, 135.0),
]


def normalize_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def quat_to_euler(w, x, y, z):
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def euler_to_quat(roll, pitch, yaw):
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


def _load_vehicle_model():
    model = dict(DEFAULT_MODEL)
    thrust = dict(DEFAULT_THRUST)
    B = np.array([
        [math.cos(math.radians(a)), math.sin(math.radians(a)),
         x * math.sin(math.radians(a)) - y * math.cos(math.radians(a))]
        for x, y, a in DEFAULT_THR_FRD
    ], dtype=float).T

    # the model of the estimation: estimation_model.json (parameters and thrust curve); without it, the defaults
    # above (model_params.json is the model of the controllers and is not read here)
    here = Path(__file__).resolve().parent
    candidates = [Path('/config'), here, here.parent.parent / 'config', here.parent.parent / 'share' / 'pladypos' / 'config']
    for d in candidates:
        mp = d / 'estimation_model.json'
        if mp.exists():
            try:
                data = json.load(open(mp, 'r', encoding='utf-8'))
                for k in model:
                    model[k] = float(data['parameters'].get(k, model[k]))
                tm = data.get('thrust_model', {})
                for k in ('k_pos', 'k_neg', 'p_pos', 'p_neg'):
                    if k in tm:
                        thrust[k] = float(tm[k])
                break
            except Exception:
                pass
    for d in candidates:
        tp = d / 'thrusters_config.json'
        if tp.exists():
            try:
                tdata = json.load(open(tp, 'r', encoding='utf-8'))
                if 'thrusters' in tdata:
                    thrs = sorted(tdata['thrusters'], key=lambda item: item['index'])
                    B = np.column_stack([
                        [float(t['force_direction_body']['cos_alpha']),
                         float(t['force_direction_body']['sin_alpha']),
                         float(t['moment_arm_m'])]
                        for t in thrs
                    ]).astype(float)
                break
            except Exception:
                pass
    return model, thrust, B


def _thrust(mu: float, k: dict) -> float:
    # f = k mu|mu| (p = 2); the estimation model may use other exponents (best approximation, not the physical model)
    mu = min(1.0, max(-1.0, mu))
    if mu >= 0.0:
        return k['k_pos'] * mu ** k.get('p_pos', 2.0)
    return -k['k_neg'] * (-mu) ** k.get('p_neg', 2.0)


class FossenEKF:
    """9-state NED/FRD Extended Kalman Filter: x = [x, y, psi, u, v, r, b_r, d_u, d_v]: online gyro yaw-rate bias and
    unknown surge/sway accelerations d_u, d_v (random walk), the part of the motion that the model does not explain
    (pool disturbance, thrust error). Without them the camera corrected only the position and the velocity stayed
    biased (T1, Dec 2026: speed 8 % below the derivative of the pose -> 3.6 cm constant lead of the controller)."""

    def __init__(self, model: dict, B: np.ndarray, thrust: dict):
        self.p = model
        self.B = B
        self.thrust = thrust
        self.x = np.zeros(9, dtype=float)
        self.P = np.diag([0.5, 0.5, 0.5, 0.2, 0.2, 0.2, 0.05, 0.01, 0.01])

        # Process noise PSD (continuous-time Q, multiplied by dt in predict)
        # b_r random walk (0.005) tracks online gyro bias steps within ~2-3 s using camera yaw
        self.Q = np.diag([0.002, 0.002, 0.002, 0.12, 0.12, 0.25, 0.005, 0.001, 0.001])

        # Measurement noise covariances
        self.R_cam = np.diag([0.015 ** 2, 0.015 ** 2, 0.025 ** 2])   # AprilTag [x, y, psi]
        self.R_imu_r = 0.015 ** 2                                     # 100 Hz gyro r + b_r

        self.H_cam = np.zeros((3, 9), dtype=float)
        self.H_cam[0, 0] = 1.0
        self.H_cam[1, 1] = 1.0
        self.H_cam[2, 2] = 1.0

        self.dist_off = False         # q_dist <= 0: d_u, d_v stay at 0
        self.bias_gate = 0.0          # sigma of the gyro innovation that marks a bias step (0: off)
        self.bias_persist = 3         # consecutive gyro samples beyond the gate
        self.bias_count = 0

        self.H_r = np.zeros((1, 9), dtype=float)
        self.H_r[0, 5] = 1.0
        self.H_r[0, 6] = 1.0
        self.I7 = np.eye(9, dtype=float)

    def reset_pose(self, x: float, y: float, psi: float):
        self.x[:] = [x, y, normalize_angle(psi), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        d0 = 0.0 if self.dist_off else 0.01
        self.P = np.diag([0.02, 0.02, 0.02, 0.10, 0.10, 0.10, 0.02, d0, d0])

    def tau_from_mu(self, mu) -> np.ndarray:
        f = np.array([_thrust(float(m), self.thrust) for m in mu], dtype=float)
        return self.B @ f

    def predict(self, dt: float, tau: np.ndarray):
        if dt <= 1e-4:
            return
        dt = min(dt, 0.15)
        p = self.p
        m1, m2, m3 = p['m11'], p['m22'], p['m33']
        xu, xuu = p['Xu'], p['Xuu']
        yv, yvv = p['Yv'], p['Yvv']
        nr, nrr = p['Nr'], p['Nrr']

        _, _, psi, u, v, r, _, d_u, d_v = self.x
        c, s = math.cos(psi), math.sin(psi)

        # Continuous-time 3-DOF Fossen dynamics in NED/FRD
        du = (tau[0] + m2 * v * r - (xu + xuu * abs(u)) * u) / m1 + d_u
        dv = (tau[1] - m1 * u * r - (yv + yvv * abs(v)) * v) / m2 + d_v
        dr = (tau[2] - (m2 - m1) * u * v - (nr + nrr * abs(r)) * r) / m3

        # State propagation (semi-implicit Euler for velocity -> position stability)
        u_new = float(np.clip(u + du * dt, -1.5, 1.5))
        v_new = float(np.clip(v + dv * dt, -1.5, 1.5))
        r_new = float(np.clip(r + dr * dt, -3.0, 3.0))
        psi_mid = psi + 0.5 * r_new * dt
        cm, sm = math.cos(psi_mid), math.sin(psi_mid)

        self.x[0] += (cm * u_new - sm * v_new) * dt
        self.x[1] += (sm * u_new + cm * v_new) * dt
        self.x[2] = normalize_angle(psi + r_new * dt)
        self.x[3] = u_new
        self.x[4] = v_new
        self.x[5] = r_new

        # Analytical Jacobian F = I + A * dt
        A = np.zeros((9, 9), dtype=float)
        A[0, 2] = -s * u - c * v
        A[0, 3] = c
        A[0, 4] = -s
        A[1, 2] = c * u - s * v
        A[1, 3] = s
        A[1, 4] = c
        A[2, 5] = 1.0

        A[3, 3] = -(xu + 2.0 * xuu * abs(u)) / m1
        A[3, 4] = (m2 * r) / m1
        A[3, 5] = (m2 * v) / m1

        A[4, 3] = -(m1 * r) / m2
        A[4, 4] = -(yv + 2.0 * yvv * abs(v)) / m2
        A[4, 5] = -(m1 * u) / m2

        A[5, 3] = -((m2 - m1) * v) / m3
        A[5, 4] = -((m2 - m1) * u) / m3
        A[5, 5] = -(nr + 2.0 * nrr * abs(r)) / m3
        A[3, 7] = 1.0
        A[4, 8] = 1.0

        F = self.I7 + A * dt
        self.P = F @ self.P @ F.T + self.Q * dt
        self.P = 0.5 * (self.P + self.P.T)

    def update_imu_r(self, r_meas: float):
        # z_imu = r + b_r
        y_innov = float(r_meas) - (self.x[5] + self.x[6])
        PHt = self.P[:, 5] + self.P[:, 6]
        S = float(PHt[5] + PHt[6] + self.R_imu_r)
        # Gyro bias steps (T1, Dec 2026: jumps of 0.05-0.1 rad/s that persist, not followed by the motion). The model
        # predicts r, so a persistent gyro innovation beyond bias_gate sigma is a bias step: the bias variance is
        # inflated and the step goes to b_r instead of r (and of the heading).
        if self.bias_gate > 0.0 and y_innov * y_innov > self.bias_gate ** 2 * S:
            self.bias_count += 1
            if self.bias_count >= self.bias_persist:
                self.P[6, 6] += y_innov * y_innov
                PHt = self.P[:, 5] + self.P[:, 6]
                S = float(PHt[5] + PHt[6] + self.R_imu_r)
                self.bias_count = 0
        else:
            self.bias_count = 0
        K = PHt / S
        self.x = self.x + K * y_innov
        self.x[2] = normalize_angle(self.x[2])
        self.x[6] = float(np.clip(self.x[6], -0.5, 0.5))
        self.x[7:9] = np.clip(self.x[7:9], -0.5, 0.5)
        IKH = self.I7 - np.outer(K, self.H_r[0])
        self.P = IKH @ self.P @ IKH.T + np.outer(K, K) * self.R_imu_r
        self.P = 0.5 * (self.P + self.P.T)

    def update_camera(self, x_cam: float, y_cam: float, psi_cam: float, reinit_ok: bool = False) -> bool:
        innov = np.array([
            x_cam - self.x[0],
            y_cam - self.x[1],
            normalize_angle(psi_cam - self.x[2]),
        ], dtype=float)

        # Reject sudden impossible AprilTag jumps (> 1.2 m in a single frame) unless re-acquiring after dropout
        if math.hypot(innov[0], innov[1]) > 1.2:
            if reinit_ok:
                self.reset_pose(x_cam, y_cam, psi_cam)
                return True
            return False

        S = self.H_cam @ self.P @ self.H_cam.T + self.R_cam
        K = self.P @ self.H_cam.T @ np.linalg.inv(S)
        self.x = self.x + K @ innov
        self.x[2] = normalize_angle(self.x[2])
        self.x[6] = float(np.clip(self.x[6], -0.5, 0.5))
        self.x[7:9] = np.clip(self.x[7:9], -0.5, 0.5)
        IKH = self.I7 - K @ self.H_cam
        self.P = IKH @ self.P @ IKH.T + K @ self.R_cam @ K.T
        self.P = 0.5 * (self.P + self.P.T)
        return True


class DirectUsvFusion(Node):
    def __init__(self):
        super().__init__('direct_usv_fusion')

        self.declare_parameter('visual_odom_topic', '/usv5/visual_odom')
        self.declare_parameter('imu_topic', '/usv5/imu/data')
        self.declare_parameter('pwm_topic', '/usv5/pwm_out')
        # commands that the Arduino actually writes to the ESCs (30 Hz; also in radio mode). Preferred over pwm_out:
        # in T1/T3 (Dec 2026) pwm_out carried commands for 2.5-3 s that never reached the motors, and the model
        # "accelerated" a vehicle at rest (estimated 0.15 m/s, camera 0.02 m/s). pwm_out is used when no feedback arrives.
        self.declare_parameter('feedback_topic', '/usv5/motor_feedback')
        self.declare_parameter('odom_topic', '/usv5/odometry/filtered')
        self.declare_parameter('frame_id', 'odom')
        self.declare_parameter('child_frame_id', 'usv5_odom')
        self.declare_parameter('imu_timeout_sec', 0.5)
        self.declare_parameter('pwm_timeout_sec', 0.5)
        self.declare_parameter('visual_timeout_sec', 3.0)   # dead reckoning without camera, then stop publishing
        self.declare_parameter('publish_rate', 50.0)
        # IMU sanity check: |a| within imu_acc_tol of gravity, |a_z| > 7 m/s^2, |p|, |q| < imu_rate_max
        self.declare_parameter('imu_acc_tol', 2.0)
        self.declare_parameter('imu_rate_max', 1.5)
        # Filter tuning from the identification and validation bags (Dec 2026, docs in
        # experimental_tools/docs/state_estimation_and_control.md): measured camera white noise 2 mm / 0.005-0.008 rad
        # (r_cam_* larger: tilt and tag errors are correlated), gyro noise 0.002-0.007 rad/s, gyro bias random walk
        # 2-3e-5 (rad/s)^2/s, model acceleration error PSD ~1e-3 (u, v) and 0.04 (r).
        self.declare_parameter('q_pos', 0.0005)
        self.declare_parameter('q_psi', 0.0001)
        self.declare_parameter('q_vel', 0.002)
        self.declare_parameter('q_r', 0.04)
        self.declare_parameter('q_bias', 0.00003)
        # random walk of the unknown accelerations d_u, d_v [m/s^2]^2/s. Offline replay of T1, validation and joystick
        # (Dec 8): the speed went from 0.92-0.94 to 0.97-0.99 of the derivative of the pose, sway velocity error
        # 18.5 -> 7.8 mm/s in T1, slightly more velocity noise. 0: d_u, d_v frozen at 0 (previous 7-state filter).
        self.declare_parameter('q_dist', 0.001)
        self.declare_parameter('r_cam_pos', 0.010)
        # The camera corrections are spread over this time constant in the published state (the filter itself is
        # corrected at once): after a camera gap the correction is a jump of 4-8 mm (T1: 22 gaps > 0.15 s in 84 s), the
        # 'vibration' seen in RViz; away from gaps the output already moves less than the camera (1.1-1.4 vs 1.8-2.2 mm
        # above 1.5 Hz). The predicted motion passes without delay. 0: publish the filter state as it is.
        self.declare_parameter('correction_blend', 0.3)
        self.declare_parameter('r_cam_psi', 0.010)
        self.declare_parameter('r_gyro', 0.007)
        # Camera delay: the tag pose is ~0.09 s old when it arrives (image stamp, same clock as this node). The
        # innovation is taken against the estimate at the image time (state history) and applied now. The delay is
        # measured per frame from the stamp; camera_delay_sec is used if the stamp is invalid. Assuming a delay
        # larger than the real one destabilizes the filter (offline replay: diverges at +0.08 s), smaller is safe.
        # Gyro bias steps (T1 run 5, Dec 2026: the gyro offset jumps by 0.05-0.1 rad/s and stays; the old filter put
        # the step into r, the controller answered with a torque spike and the heading moved by up to 0.1 rad). A gyro
        # innovation beyond bias_gate sigma (model-predicted r) is taken as a bias step (0: off).
        self.declare_parameter('bias_gate', 3.0)
        self.declare_parameter('bias_persist', 1)
        self.declare_parameter('camera_delay_comp', True)
        self.declare_parameter('camera_delay_sec', 0.09)
        self.declare_parameter('camera_delay_max', 0.30)

        self.visual_odom_topic = self.get_parameter('visual_odom_topic').value
        self.imu_topic = self.get_parameter('imu_topic').value
        self.pwm_topic = self.get_parameter('pwm_topic').value
        self.odom_topic = self.get_parameter('odom_topic').value
        self.frame_id = self.get_parameter('frame_id').value
        self.child_frame_id = self.get_parameter('child_frame_id').value
        self.imu_timeout_sec = float(self.get_parameter('imu_timeout_sec').value)
        self.pwm_timeout_sec = float(self.get_parameter('pwm_timeout_sec').value)
        self.visual_timeout_sec = float(self.get_parameter('visual_timeout_sec').value)
        self.imu_acc_tol = float(self.get_parameter('imu_acc_tol').value)
        self.imu_rate_max = float(self.get_parameter('imu_rate_max').value)
        self.imu_bad = 0                                 # consecutive rejected IMU samples

        model, thrust, B = _load_vehicle_model()
        self.ekf = FossenEKF(model, B, thrust)
        gp = lambda n: float(self.get_parameter(n).value)
        self.ekf.Q = np.diag([gp('q_pos'), gp('q_pos'), gp('q_psi'), gp('q_vel'), gp('q_vel'), gp('q_r'), gp('q_bias'),
                              gp('q_dist'), gp('q_dist')])
        if gp('q_dist') <= 0.0:                      # disturbance states off: no initial uncertainty either
            self.ekf.dist_off = True
        self.ekf.R_cam = np.diag([gp('r_cam_pos') ** 2, gp('r_cam_pos') ** 2, gp('r_cam_psi') ** 2])
        self.ekf.R_imu_r = gp('r_gyro') ** 2
        self.ekf.bias_gate = gp('bias_gate')
        self.ekf.bias_persist = int(self.get_parameter('bias_persist').value)
        self.delay_comp = bool(self.get_parameter('camera_delay_comp').value)
        self.delay_default = gp('camera_delay_sec')
        self.delay_max = gp('camera_delay_max')
        self.hist = deque(maxlen=200)                    # (time, x, y, psi) after every predict/update, ~1 s

        self.odom_pub = self.create_publisher(Odometry, self.odom_topic, 10)
        # raw AprilTag pose (NED x, y, yaw; header = stamp of /usv5/visual_odom) for the model identification:
        # /usv5/visual_odom is not bridged by Zenoh, this topic is
        self.cam_pub = self.create_publisher(PoseStamped, '/usv5/camera_pose', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(Odometry, self.visual_odom_topic, self.visual_cb, 10)
        self.create_subscription(Imu, self.imu_topic, self.imu_cb, 20)
        self.create_subscription(Float32MultiArray, self.pwm_topic, self.pwm_cb, 10)
        self.create_subscription(Float32MultiArray, self.get_parameter('feedback_topic').value, self.feedback_cb, 10)
        self.last_fb_time = None

        self.has_visual = False
        self.last_vis_time = None
        self.last_predict_time = None
        self.last_pub_time = 0.0

        self.imu_roll = 0.0
        self.imu_pitch = 0.0
        self.last_imu_time = None

        self.last_tau = np.zeros(3, dtype=float)
        self.last_pwm_time = None

        self.pub_period = 1.0 / float(self.get_parameter('publish_rate').value)
        self.blend_tau = float(self.get_parameter('correction_blend').value)
        self.blend = np.zeros(6)          # published state = filter state + blend (x, y, psi, u, v, r)
        self.blend_t = None
        self.create_timer(self.pub_period, self.timer_tick)
        self.get_logger().info(
            "Fossen Model-Based 9-State EKF Fusion ready on server (NED/FRD, camera + IMU + /usv5/pwm_out); "
            f"q_pos {gp('q_pos'):g} q_psi {gp('q_psi'):g} q_vel {gp('q_vel'):g} q_bias {gp('q_bias'):g} q_dist {gp('q_dist'):g} "
            f"r_cam_pos {gp('r_cam_pos'):g} r_cam_psi {gp('r_cam_psi'):g} r_gyro {gp('r_gyro'):g} q_r {gp('q_r'):g} "
            f"bias_gate {gp('bias_gate'):g} camera delay compensation {self.delay_comp} (default {self.delay_default:g} s)"
        )
        self.get_logger().info(
            f"estimation model: m11 {model['m11']:g} m22 {model['m22']:g} m33 {model['m33']:g}, thrust "
            f"{thrust['k_pos']:g} mu^{thrust.get('p_pos', 2.0):g} / -{thrust['k_neg']:g} |mu|^{thrust.get('p_neg', 2.0):g} N")

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _active_tau(self, now_sec: float) -> np.ndarray:
        if self.last_pwm_time is not None and (now_sec - self.last_pwm_time) <= self.pwm_timeout_sec:
            return self.last_tau
        return np.zeros(3, dtype=float)

    def _camera_lost(self, now_sec: float) -> bool:
        return self.last_vis_time is not None and (now_sec - self.last_vis_time) > self.visual_timeout_sec

    def _predict_to(self, now_sec: float):
        if not self.has_visual:
            return
        if self.last_predict_time is None:
            self.last_predict_time = now_sec
            return
        # dead reckoning (model + commands + gyro) only up to visual_timeout_sec without camera
        if self._camera_lost(now_sec):
            self.last_predict_time = now_sec
            return
        dt = now_sec - self.last_predict_time
        if dt > 1e-4:
            self.ekf.predict(dt, self._active_tau(now_sec))
            self.last_predict_time = now_sec
            self.hist.append((now_sec, self.ekf.x[0], self.ekf.x[1], self.ekf.x[2]))

    def feedback_cb(self, msg: Float32MultiArray):
        if len(msg.data) >= 4:
            if self.last_fb_time is None:
                self.get_logger().info('motor feedback received: the model uses the commands applied by the Arduino')
            self.last_tau = self.ekf.tau_from_mu(msg.data[:4])
            self.last_fb_time = self.last_pwm_time = self._now_sec()

    def pwm_cb(self, msg: Float32MultiArray):
        if self.last_fb_time is not None and self._now_sec() - self.last_fb_time < 0.3:
            return                                       # the feedback of the Arduino is newer and real
        if len(msg.data) >= 4:
            self.last_tau = self.ekf.tau_from_mu(msg.data[:4])
            self.last_pwm_time = self._now_sec()

    def _imu_valid(self, msg: Imu) -> bool:
        a, w = msg.linear_acceleration, msg.angular_velocity
        vals = (a.x, a.y, a.z, w.x, w.y, w.z)
        if not all(math.isfinite(v) for v in vals):
            return False
        g = math.sqrt(a.x * a.x + a.y * a.y + a.z * a.z)
        return (abs(g - 9.81) < self.imu_acc_tol and abs(a.z) > 7.0 and abs(w.x) < self.imu_rate_max
                and abs(w.y) < self.imu_rate_max and abs(w.z) < 3.0)

    def imu_cb(self, msg: Imu):
        now_sec = self._now_sec()
        if not self._imu_valid(msg):
            self.imu_bad += 1
            if self.imu_bad >= 50:
                self.get_logger().error('IMU data not physical (accelerometer / rates): gyro ignored, camera + model '
                                        'only. Check the IMU (restart its driver).', throttle_duration_sec=5.0)
            return
        if self.imu_bad >= 50:
            self.get_logger().info('IMU data valid again')
        self.imu_bad = 0
        self.last_imu_time = now_sec

        if self.has_visual:
            self._predict_to(now_sec)
            self.ekf.update_imu_r(float(msg.angular_velocity.z))

    def visual_cb(self, msg: Odometry):
        ori = msg.pose.pose.orientation
        pos = msg.pose.pose.position
        if ori.w == 0.0 and ori.x == 0.0 and ori.y == 0.0 and ori.z == 0.0:
            return

        # Camera optical frame is NED (+x North, +y East, +z Down); body is FRD: R_ned_frd = R_cam_tag @ Rx(pi)
        raw_x = float(pos.x)
        raw_y = float(pos.y)
        w_q = -ori.x
        x_q = ori.w
        y_q = ori.z
        z_q = -ori.y
        norm = math.sqrt(w_q * w_q + x_q * x_q + y_q * y_q + z_q * z_q)
        if norm > 1e-12:
            w_q /= norm; x_q /= norm; y_q /= norm; z_q /= norm
        else:
            w_q, x_q, y_q, z_q = 1.0, 0.0, 0.0, 0.0

        # Reject inverted tag detections (FRD +Z must align with NED +Z down)
        z_dot = 1.0 - 2.0 * (x_q * x_q + y_q * y_q)
        if z_dot <= 0.0:
            return

        cam_yaw = math.atan2(2.0 * (w_q * z_q + x_q * y_q), 1.0 - 2.0 * (y_q * y_q + z_q * z_q))
        now_sec = self._now_sec()

        cp = PoseStamped()
        cp.header.stamp = msg.header.stamp
        cp.header.frame_id = 'odom'
        cp.pose.position.x, cp.pose.position.y = raw_x, raw_y
        cp.pose.orientation.z, cp.pose.orientation.w = math.sin(0.5 * cam_yaw), math.cos(0.5 * cam_yaw)
        self.cam_pub.publish(cp)

        if not self.has_visual:
            self.ekf.reset_pose(raw_x, raw_y, cam_yaw)
            self.blend[:] = 0.0
            self.has_visual = True
            self.last_predict_time = now_sec
        else:
            reinit_ok = self._camera_lost(now_sec)
            if reinit_ok:
                self.get_logger().info(f'camera back after {now_sec - self.last_vis_time:.1f} s: re-initialized')
            self._predict_to(now_sec)
            zx, zy, zpsi = raw_x, raw_y, cam_yaw
            if self.delay_comp and self.hist:
                # innovation against the estimate at the image time, applied to the current state
                stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
                lag = now_sec - stamp
                if not (0.0 <= lag <= self.delay_max):
                    lag = self.delay_default
                tp = now_sec - lag
                past = next((h for h in reversed(self.hist) if h[0] <= tp), self.hist[0])
                zx = self.ekf.x[0] + (raw_x - past[1])
                zy = self.ekf.x[1] + (raw_y - past[2])
                zpsi = self.ekf.x[2] + normalize_angle(cam_yaw - past[3])
            before = self.ekf.x[:6].copy()
            self.ekf.update_camera(zx, zy, zpsi, reinit_ok=reinit_ok)
            if reinit_ok or self.blend_tau <= 0.0:
                self.blend[:] = 0.0
            else:                          # keep the published state continuous, then let it converge
                d = self.ekf.x[:6] - before
                d[2] = normalize_angle(d[2])
                self.blend -= d
            if reinit_ok:
                self.hist.clear()
            self.hist.append((now_sec, self.ekf.x[0], self.ekf.x[1], self.ekf.x[2]))

        self.last_vis_time = now_sec

    def timer_tick(self):
        """Publication at a fixed rate only (publishing also on every camera frame gave intervals of 14-47 ms)."""
        if not self.has_visual:
            return
        now_sec = self._now_sec()
        # Camera lost for longer than visual_timeout_sec: stop publishing; the controller stops the thrusters after its
        # odom_timeout instead of pushing on an estimate that drifts.
        if self._camera_lost(now_sec):
            self.get_logger().warn('camera lost: odometry not published', throttle_duration_sec=2.0)
            return
        self._predict_to(now_sec)
        self._publish_fused_state(now_sec)

    def _publish_fused_state(self, now_sec: float):
        self.last_pub_time = now_sec
        stamp = self.get_clock().now().to_msg()

        if self.blend_tau > 0.0 and self.blend_t is not None:
            self.blend *= math.exp(-max(0.0, now_sec - self.blend_t) / self.blend_tau)
        self.blend_t = now_sec
        s = self.ekf.x[:6] + self.blend
        x, y, u, v, r = [float(val) for val in (s[0], s[1], s[3], s[4], s[5])]
        yaw = normalize_angle(float(s[2]))
        qw, qx, qy, qz = euler_to_quat(0.0, 0.0, yaw)      # planar vehicle: yaw only
        P = self.ekf.P

        odom_msg = Odometry()
        odom_msg.header.stamp = stamp
        odom_msg.header.frame_id = self.frame_id
        odom_msg.child_frame_id = self.child_frame_id
        odom_msg.pose.pose.position.x = x
        odom_msg.pose.pose.position.y = y
        odom_msg.pose.pose.position.z = 0.0
        odom_msg.pose.pose.orientation.w = qw
        odom_msg.pose.pose.orientation.x = qx
        odom_msg.pose.pose.orientation.y = qy
        odom_msg.pose.pose.orientation.z = qz
        odom_msg.twist.twist.linear.x = u
        odom_msg.twist.twist.linear.y = v
        odom_msg.twist.twist.angular.z = r
        cov = [0.0] * 36                                     # x, y, z, roll, pitch, yaw
        cov[0], cov[1], cov[5], cov[6], cov[7], cov[11] = P[0, 0], P[0, 1], P[0, 2], P[1, 0], P[1, 1], P[1, 2]
        cov[30], cov[31], cov[35] = P[2, 0], P[2, 1], P[2, 2]
        cov[14] = cov[21] = cov[28] = 1e-6
        odom_msg.pose.covariance = cov
        tw = [0.0] * 36
        tw[0], tw[1], tw[5], tw[6], tw[7], tw[11] = P[3, 3], P[3, 4], P[3, 5], P[4, 3], P[4, 4], P[4, 5]
        tw[30], tw[31], tw[35] = P[5, 3], P[5, 4], P[5, 5]
        tw[14] = tw[21] = tw[28] = 1e-6
        odom_msg.twist.covariance = tw
        self.odom_pub.publish(odom_msg)

        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = self.frame_id
        tf_msg.child_frame_id = self.child_frame_id
        tf_msg.transform.translation.x = x
        tf_msg.transform.translation.y = y
        tf_msg.transform.translation.z = 0.0
        tf_msg.transform.rotation.w = qw
        tf_msg.transform.rotation.x = qx
        tf_msg.transform.rotation.y = qy
        tf_msg.transform.rotation.z = qz
        self.tf_broadcaster.sendTransform(tf_msg)


def main(args=None):
    rclpy.init()
    node = DirectUsvFusion()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
