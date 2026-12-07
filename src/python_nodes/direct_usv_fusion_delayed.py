#!/usr/bin/env python3
"""
direct_usv_fusion_delayed.py (EXPERIMENTAL, not deployed: run 2-3 of T1 Dec 2026 oscillated; see experimental_tools docs)
Model-based Extended Kalman Filter for PlaDyPos on the server (rawfie): model and gyro predict, camera corrects.

Convention: NED inertial frame (+x North, +y East, +z Down) / FRD body frame (+x Forward, +y Right, +z Down).
State vector: x = [x, y, psi, u, v, r, b_r, d_u, d_v, d_r, b_ax, b_ay]^T
  b_r, b_a: gyro and accelerometer biases; d: body-frame acceleration absorbing model mismatch and external forces (random walk).

1. Prediction (30 Hz and on every measurement): identified 3-DOF Fossen model driven by the thrust of /usv5/pwm_out
   (asymmetric Richards curve, allocation matrix B) plus d. Stops if the camera is lost for > visual_timeout_sec.
2. IMU (/usv5/imu/data) at its full rate: gyro r + b_r. Optional (use_accel, off): accelerometer
   (u_dot - r v, v_dot + r u) + b_a against the model accelerations + d; it needs gravity compensation first.
   The IMU orientation gives roll/pitch only (visualization).
3. Camera (/usv5/visual_odom, AprilTag): x, y, psi with Joseph-form update and a jump gate. The pose is fused at the
   instant of the image (header stamp, or arrival time - camera_delay): the filter rewinds to that instant and
   replays the gyro and thrust inputs received since then, so the camera latency does not lag the estimate.
4. Outputs: /usv5/odometry/filtered (30 Hz and on every camera frame), TF odom -> usv5_odom.
"""

import json
import math
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32MultiArray
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


# Default stage-2 identified 9-parameter Fossen model (pladypos/config/model_params.json)
DEFAULT_MODEL = {
    'm11': 28.944808, 'm22': 38.524132, 'm33': 1.759612,
    'Xu': 33.579519,  'Xuu': 0.855104,
    'Yv': 20.406021,  'Yvv': 15.347214,
    'Nr': 2.930326,   'Nrr': 0.348654,
}

# Asymmetric Richards thrust curve (pladypos/config/thrusters_config.json)
DEFAULT_RICHARDS = {
    'A_pos': 1e-06,     'K_pos': 500.0,   'B_pos': 2.069822, 'v_pos': 0.100673, 'C_pos': 1.383623, 'M_pos': 1e-05,
    'maxForceFwd': 8.349216,
    'A_neg': -8.000065, 'K_neg': -1e-05,  'B_neg': 3.501379, 'v_neg': 0.911514, 'C_neg': 0.961836, 'M_neg': -1.0,
    'maxForceRev': -4.180447,
    'deadzone': 0.01,
}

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
    richards = dict(DEFAULT_RICHARDS)
    B = np.array([
        [math.cos(math.radians(a)), math.sin(math.radians(a)),
         x * math.sin(math.radians(a)) - y * math.cos(math.radians(a))]
        for x, y, a in DEFAULT_THR_FRD
    ], dtype=float).T

    candidates = [Path('/config'), Path(__file__).resolve().parent.parent.parent / 'config']
    for d in candidates:
        mp = d / 'model_params.json'
        if mp.exists():
            try:
                data = json.load(open(mp, 'r', encoding='utf-8'))
                params = data.get('parameters', data)
                for k in model:
                    if k in params:
                        model[k] = float(params[k])
                break
            except Exception:
                pass
    for d in candidates:
        tp = d / 'thrusters_config.json'
        if tp.exists():
            try:
                tdata = json.load(open(tp, 'r', encoding='utf-8'))
                if 'thruster_curve' in tdata:
                    for k, v in tdata['thruster_curve'].items():
                        if isinstance(v, (int, float)):
                            richards[k] = float(v)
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
    return model, richards, B


def _richards_thrust(mu: float, r: dict) -> float:
    dz = r['deadzone']
    if mu > dz:
        val = r['A_pos'] + (r['K_pos'] - r['A_pos']) / (
            r['C_pos'] + math.exp(-r['B_pos'] * (mu - r['M_pos']))
        ) ** (1.0 / r['v_pos'])
        return min(r['maxForceFwd'], max(0.0, val))
    if mu < -dz:
        val = r['A_neg'] + (r['K_neg'] - r['A_neg']) / (
            r['C_neg'] + math.exp(-r['B_neg'] * (mu - r['M_neg']))
        ) ** (1.0 / r['v_neg'])
        return max(r['maxForceRev'], min(0.0, val))
    return 0.0


class FossenEKF:
    """12-state NED/FRD EKF: x = [x, y, psi, u, v, r, b_r, d_u, d_v, d_r, b_ax, b_ay].

    The identified Fossen model, driven by the thrust of the commanded PWM, predicts the motion; d = (d_u, d_v, d_r)
    is a slowly varying body-frame acceleration that absorbs the model mismatch and the external forces (current,
    wind, tether), so that the predicted velocity is not biased when the model is not exact. The gyro measures
    r + b_r and the camera corrects the pose. Without d, a model that predicts a slower vehicle than the real one gives
    a velocity estimate that is systematically too low, and a sliding mode controller that drives s = nu - nu_d to
    zero with that velocity keeps a steady position error b / lambda.
    The accelerometer measures the real acceleration (u_dot - r v, v_dot + r u) + b_a, so d follows the real thrust
    (gain errors, dead zone) within a fraction of a second; b_a (mounting tilt, bias) is separated from d by the camera.
    """

    NX = 12

    def __init__(self, model: dict, B: np.ndarray, richards: dict):
        self.p = model
        self.B = B
        self.richards = richards
        self.x = np.zeros(self.NX, dtype=float)
        self.P = np.diag([0.5, 0.5, 0.5, 0.2, 0.2, 0.2, 0.05, 0.05, 0.05, 0.2, 0.04, 0.04])

        # Process noise PSD (continuous-time, multiplied by dt in predict). The velocities follow the model (q_vel)
        # and the camera corrects them (position-velocity observer at ~0.75 Hz, damping 0.8); d adapts in a few
        # seconds (q_dist). Both can be changed with the ROS parameters q_vel and q_dist (set_trust).
        self.Q = np.diag([1e-4, 1e-4, 1e-4,           # x, y, psi
                          0.004, 0.004, 0.02,          # u, v, r
                          2e-4,                        # b_r
                          0.004, 0.004, 0.04,          # d_u, d_v, d_r
                          2e-5, 2e-5])                 # b_ax, b_ay
        self.d_max = np.array([0.6, 0.6, 1.5])         # |d| bound [m/s^2, m/s^2, rad/s^2]

        # Measurement noise covariances
        self.R_cam = np.diag([0.010 ** 2, 0.010 ** 2, 0.020 ** 2])   # AprilTag [x, y, psi]
        self.R_imu_r = 0.01 ** 2                                      # gyro r + b_r
        self.R_acc = np.diag([0.25 ** 2, 0.25 ** 2])                  # accelerometer (hull vibration)
        self.tau = np.zeros(3, dtype=float)                           # thrust of the last prediction

        self.H_cam = np.zeros((3, self.NX), dtype=float)
        self.H_cam[0, 0] = 1.0
        self.H_cam[1, 1] = 1.0
        self.H_cam[2, 2] = 1.0
        self.H_r = np.zeros(self.NX, dtype=float)
        self.H_r[5] = 1.0
        self.H_r[6] = 1.0
        self.I = np.eye(self.NX, dtype=float)

    def set_trust(self, q_vel: float, q_dist: float):
        """Process noise of (u, v) and (d_u, d_v): larger q_vel = velocity follows the camera more than the model;
        larger q_dist = faster adaptation of the model bias d."""
        self.Q[3, 3] = self.Q[4, 4] = q_vel
        self.Q[7, 7] = self.Q[8, 8] = q_dist
        self.Q[9, 9] = 10.0 * q_dist

    def reset_pose(self, x: float, y: float, psi: float):
        b_r, b_a = self.x[6], self.x[10:12].copy()       # keep the sensor biases learnt so far
        self.x[:] = 0.0
        self.x[:3] = [x, y, normalize_angle(psi)]
        self.x[6] = b_r
        self.x[10:12] = b_a
        self.P = np.diag([0.02, 0.02, 0.02, 0.10, 0.10, 0.10, 0.02, 0.05, 0.05, 0.2, 0.01, 0.01])

    def copy_state(self):
        return self.x.copy(), self.P.copy()

    def set_state(self, x, P):
        self.x = x.copy()
        self.P = P.copy()

    def tau_from_mu(self, mu) -> np.ndarray:
        f = np.array([_richards_thrust(float(np.clip(m, -1.0, 1.0)), self.richards) for m in mu], dtype=float)
        return self.B @ f

    def predict(self, dt: float, tau: np.ndarray):
        if dt <= 1e-5:
            return
        while dt > 1e-5:                                  # sub-steps of at most 20 ms
            h = min(dt, 0.02)
            self._predict_step(h, tau)
            dt -= h

    def _predict_step(self, dt: float, tau: np.ndarray):
        self.tau = np.asarray(tau, dtype=float)
        p = self.p
        m1, m2, m3 = p['m11'], p['m22'], p['m33']
        xu, xuu = p['Xu'], p['Xuu']
        yv, yvv = p['Yv'], p['Yvv']
        nr, nrr = p['Nr'], p['Nrr']

        _, _, psi, u, v, r, _, d_u, d_v, d_r = self.x[:10]
        c, s = math.cos(psi), math.sin(psi)

        du = (tau[0] + m2 * v * r - (xu + xuu * abs(u)) * u) / m1 + d_u
        dv = (tau[1] - m1 * u * r - (yv + yvv * abs(v)) * v) / m2 + d_v
        dr = (tau[2] - (m2 - m1) * u * v - (nr + nrr * abs(r)) * r) / m3 + d_r

        u_new = float(np.clip(u + du * dt, -1.5, 1.5))
        v_new = float(np.clip(v + dv * dt, -1.5, 1.5))
        r_new = float(np.clip(r + dr * dt, -3.0, 3.0))
        psi_mid = psi + 0.5 * (r + r_new) * 0.5 * dt
        cm, sm = math.cos(psi_mid), math.sin(psi_mid)
        um, vm = 0.5 * (u + u_new), 0.5 * (v + v_new)

        self.x[0] += (cm * um - sm * vm) * dt
        self.x[1] += (sm * um + cm * vm) * dt
        self.x[2] = normalize_angle(psi + 0.5 * (r + r_new) * dt)
        self.x[3] = u_new
        self.x[4] = v_new
        self.x[5] = r_new

        A = np.zeros((self.NX, self.NX), dtype=float)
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
        A[3, 7] = 1.0
        A[4, 3] = -(m1 * r) / m2
        A[4, 4] = -(yv + 2.0 * yvv * abs(v)) / m2
        A[4, 5] = -(m1 * u) / m2
        A[4, 8] = 1.0
        A[5, 3] = -((m2 - m1) * v) / m3
        A[5, 4] = -((m2 - m1) * u) / m3
        A[5, 5] = -(nr + 2.0 * nrr * abs(r)) / m3
        A[5, 9] = 1.0

        F = self.I + A * dt
        self.P = F @ self.P @ F.T + self.Q * dt
        self.P = 0.5 * (self.P + self.P.T)

    def _clip(self):
        self.x[2] = normalize_angle(self.x[2])
        self.x[6] = float(np.clip(self.x[6], -0.5, 0.5))
        self.x[7:10] = np.clip(self.x[7:10], -self.d_max, self.d_max)
        self.x[10:12] = np.clip(self.x[10:12], -0.6, 0.6)

    def update_accel(self, ax: float, ay: float, tau=None):
        """Accelerometer (body x, y, FRD): z = (u_dot - r v, v_dot + r u) + b_a, u_dot and v_dot from the model + d."""
        p = self.p
        m1, m2 = p['m11'], p['m22']
        xu, xuu, yv, yvv = p['Xu'], p['Xuu'], p['Yv'], p['Yvv']
        tau = self.tau if tau is None else tau
        u, v, r = self.x[3:6]
        d_u, d_v = self.x[7:9]
        b_ax, b_ay = self.x[10:12]
        du = (tau[0] + m2 * v * r - (xu + xuu * abs(u)) * u) / m1 + d_u
        dv = (tau[1] - m1 * u * r - (yv + yvv * abs(v)) * v) / m2 + d_v
        h = np.array([du - r * v + b_ax, dv + r * u + b_ay])
        H = np.zeros((2, self.NX), dtype=float)
        H[0, 3] = -(xu + 2.0 * xuu * abs(u)) / m1
        H[0, 4] = (m2 / m1 - 1.0) * r
        H[0, 5] = (m2 / m1 - 1.0) * v
        H[0, 7] = 1.0
        H[0, 10] = 1.0
        H[1, 3] = (1.0 - m1 / m2) * r
        H[1, 4] = -(yv + 2.0 * yvv * abs(v)) / m2
        H[1, 5] = (1.0 - m1 / m2) * u
        H[1, 8] = 1.0
        H[1, 11] = 1.0
        innov = np.array([ax, ay], dtype=float) - h
        S = H @ self.P @ H.T + self.R_acc
        if float(innov @ np.linalg.solve(S, innov)) > 25.0:      # 5-sigma gate (impacts, contact with the wall)
            return
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ innov
        self._clip()
        IKH = self.I - K @ H
        self.P = IKH @ self.P @ IKH.T + K @ self.R_acc @ K.T
        self.P = 0.5 * (self.P + self.P.T)

    def update_imu_r(self, r_meas: float):
        y_innov = float(r_meas) - (self.x[5] + self.x[6])
        PHt = self.P @ self.H_r
        S = float(self.H_r @ PHt + self.R_imu_r)
        K = PHt / S
        self.x = self.x + K * y_innov
        self._clip()
        IKH = self.I - np.outer(K, self.H_r)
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
        self._clip()
        IKH = self.I - K @ self.H_cam
        self.P = IKH @ self.P @ IKH.T + K @ self.R_cam @ K.T
        self.P = 0.5 * (self.P + self.P.T)
        return True


class DelayedFusion:
    """Fuses the camera at the instant the image was taken, not when the pose arrives.

    The AprilTag pose arrives some tens to hundreds of milliseconds after the image (detection, network). Applying it
    as if it were current pulls the estimate back along the path and injects a velocity error. Here the filter keeps
    a short history of its states and of the inputs (gyro, thrust); a camera pose with a past stamp rewinds the filter
    to that instant, is fused there, and the gyro and thrust inputs received since then are applied again.
    """

    def __init__(self, ekf: FossenEKF, horizon: float = 1.0):
        self.ekf = ekf
        self.horizon = horizon
        self.t = None                      # time of the current filter state
        self.tau = np.zeros(3, dtype=float)
        self.events = []                   # (t, kind, data) applied after the oldest snapshot
        self.snaps = []                    # (t, x, P, tau) state right after each event

    def reset(self, t: float):
        self.t = t
        self.events = []
        self.snaps = [(t, *self.ekf.copy_state(), self.tau.copy())]

    def advance(self, t: float, tau_active: bool = True):
        if self.t is None or t <= self.t:
            return
        self.ekf.predict(t - self.t, self.tau if tau_active else np.zeros(3))
        self.t = t

    def _apply(self, kind, data):
        if kind == 'imu':                  # (gyro z, accel x, accel y) or (gyro z, None, None)
            self.ekf.update_imu_r(data[0])
            if data[1] is not None:
                self.ekf.update_accel(data[1], data[2], self.tau)
        elif kind == 'tau':
            self.tau = np.asarray(data, dtype=float).copy()
        elif kind == 'cam':
            self.ekf.update_camera(*data)

    def _record(self, t, kind, data):
        self.events.append((t, kind, data))
        self.snaps.append((t, *self.ekf.copy_state(), self.tau.copy()))
        while len(self.snaps) > 2 and self.snaps[1][0] < t - self.horizon:
            self.snaps.pop(0)
            self.events.pop(0)

    def add(self, t: float, kind: str, data):
        """Apply a measurement or input stamped at t (t may be in the past for the camera)."""
        if self.t is None:
            return
        if t >= self.t or kind != 'cam':
            self.advance(t)
            self._apply(kind, data)
            self._record(max(t, self.t), kind, data)
            return
        # out-of-sequence camera pose: rewind to the last snapshot not later than t, fuse, replay
        k = max((i for i, sn in enumerate(self.snaps) if sn[0] <= t), default=None)
        if k is None:                      # older than the history: fuse now
            self._apply(kind, data)
            self._record(self.t, kind, data)
            return
        t_now = self.t
        later = self.events[k:]            # events[i] produced snaps[i + 1]
        t_s, x_s, P_s, tau_s = self.snaps[k]
        self.ekf.set_state(x_s, P_s)
        self.tau = tau_s.copy()
        self.t = t_s
        self.events = self.events[:k]
        self.snaps = self.snaps[:k + 1]
        pending = sorted(later + [(t, kind, data)], key=lambda ev: ev[0])
        for te, ke, de in pending:
            self.advance(te)
            self._apply(ke, de)
            self.events.append((te, ke, de))
            self.snaps.append((te, *self.ekf.copy_state(), self.tau.copy()))
        self.advance(t_now)


class DirectUsvFusion(Node):
    def __init__(self):
        super().__init__('direct_usv_fusion')

        self.declare_parameter('visual_odom_topic', '/usv5/visual_odom')
        self.declare_parameter('imu_topic', '/usv5/imu/data')
        self.declare_parameter('pwm_topic', '/usv5/pwm_out')
        self.declare_parameter('odom_topic', '/usv5/odometry/filtered')
        self.declare_parameter('frame_id', 'odom')
        self.declare_parameter('child_frame_id', 'usv5_odom')
        self.declare_parameter('imu_timeout_sec', 0.5)
        self.declare_parameter('pwm_timeout_sec', 0.5)
        self.declare_parameter('visual_timeout_sec', 1.5)
        # Camera time: the header stamp of /usv5/visual_odom (instant of the image, same clock as this node) is used
        # when it is not older than max_camera_delay; otherwise the arrival time minus camera_delay.
        self.declare_parameter('use_camera_stamp', True)
        self.declare_parameter('camera_delay', 0.08)
        self.declare_parameter('max_camera_delay', 0.6)
        # accelerometer x, y of /usv5/imu/data (imu_link aligned with the FRD body axes) fused with the model.
        # Off: in T1 the hull pitch and roll put 3-6 times more gravity than real acceleration into ax, ay near 0.4 Hz;
        # it needs gravity compensation with a reliable roll/pitch before it can be used.
        self.declare_parameter('use_accel', False)
        # trust in the model: process noise of the velocities and of the model bias d (see FossenEKF.set_trust).
        # 0.004 / 0.004: smooth velocity, model bias removed in a few s. 0.03 / 0.0003: velocity follows the camera
        # more (observer ~1.1 Hz, like the filter before Dec 2026), d only removes slow biases.
        self.declare_parameter('q_vel', 0.004)
        self.declare_parameter('q_dist', 0.004)

        self.visual_odom_topic = self.get_parameter('visual_odom_topic').value
        self.imu_topic = self.get_parameter('imu_topic').value
        self.pwm_topic = self.get_parameter('pwm_topic').value
        self.odom_topic = self.get_parameter('odom_topic').value
        self.frame_id = self.get_parameter('frame_id').value
        self.child_frame_id = self.get_parameter('child_frame_id').value
        self.imu_timeout_sec = float(self.get_parameter('imu_timeout_sec').value)
        self.pwm_timeout_sec = float(self.get_parameter('pwm_timeout_sec').value)
        self.visual_timeout_sec = float(self.get_parameter('visual_timeout_sec').value)
        self.use_camera_stamp = bool(self.get_parameter('use_camera_stamp').value)
        self.camera_delay = float(self.get_parameter('camera_delay').value)
        self.max_camera_delay = float(self.get_parameter('max_camera_delay').value)
        self.use_accel = bool(self.get_parameter('use_accel').value)

        model, richards, B = _load_vehicle_model()
        self.ekf = FossenEKF(model, B, richards)
        self.ekf.set_trust(float(self.get_parameter('q_vel').value), float(self.get_parameter('q_dist').value))
        self.fusion = DelayedFusion(self.ekf, horizon=max(1.0, self.max_camera_delay + 0.4))

        self.odom_pub = self.create_publisher(Odometry, self.odom_topic, 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(Odometry, self.visual_odom_topic, self.visual_cb, 10)
        self.create_subscription(Imu, self.imu_topic, self.imu_cb, 50)
        self.create_subscription(Float32MultiArray, self.pwm_topic, self.pwm_cb, 10)

        self.has_visual = False
        self.last_vis_time = None          # arrival time of the last camera pose
        self.last_pub_time = 0.0
        self.delay_stats = []

        self.imu_roll = 0.0
        self.imu_pitch = 0.0
        self.last_imu_time = None
        self.last_pwm_time = None
        self.tau_zeroed = True

        self.create_timer(1.0 / 30.0, self.timer_tick)
        self.create_timer(10.0, self.report)
        self.get_logger().info(
            "Fossen EKF (pose, velocity, gyro bias, model disturbance) with delayed camera fusion ready "
            f"(NED/FRD, camera + IMU + /usv5/pwm_out); q_vel {self.ekf.Q[3, 3]:g}, q_dist {self.ekf.Q[7, 7]:g}, "
            f"accelerometer {'on' if self.use_accel else 'off'}."
        )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _camera_lost(self, now_sec: float) -> bool:
        return self.last_vis_time is None or (now_sec - self.last_vis_time) > self.visual_timeout_sec

    def _advance(self, now_sec: float):
        """Predict up to now; without camera for too long the filter holds (no dead-reckoning drift)."""
        if self._camera_lost(now_sec):
            self.fusion.reset(now_sec)
            return
        if not self.tau_zeroed and (self.last_pwm_time is None or now_sec - self.last_pwm_time > self.pwm_timeout_sec):
            self.fusion.add(now_sec, 'tau', np.zeros(3))      # PWM silent: only the water damping acts
            self.tau_zeroed = True
        self.fusion.advance(now_sec)

    def pwm_cb(self, msg: Float32MultiArray):
        if len(msg.data) < 4:
            return
        now_sec = self._now_sec()
        self.last_pwm_time = now_sec
        self.tau_zeroed = False
        if self.has_visual and not self._camera_lost(now_sec):
            self.fusion.add(now_sec, 'tau', self.ekf.tau_from_mu(msg.data[:4]))
        else:
            self.fusion.tau = self.ekf.tau_from_mu(msg.data[:4])

    def imu_cb(self, msg: Imu):
        ori = msg.orientation
        now_sec = self._now_sec()
        if not (ori.w == 0.0 and ori.x == 0.0 and ori.y == 0.0 and ori.z == 0.0):
            r_ang, p_ang, _ = quat_to_euler(ori.w, ori.x, ori.y, ori.z)
            self.imu_roll = r_ang
            self.imu_pitch = p_ang
        self.last_imu_time = now_sec
        # the IMU runs on the vehicle with its own clock: its arrival time is used (Zenoh latency of a few ms)
        if self.has_visual and not self._camera_lost(now_sec):
            self._advance(now_sec)
            acc = msg.linear_acceleration
            if self.use_accel:
                data = (float(msg.angular_velocity.z), float(acc.x), float(acc.y))
            else:
                data = (float(msg.angular_velocity.z), None, None)
            self.fusion.add(now_sec, 'imu', data)

    def visual_cb(self, msg: Odometry):
        ori = msg.orientation if hasattr(msg, 'orientation') else msg.pose.pose.orientation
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

        # instant of the image
        t_meas = now_sec - self.camera_delay
        if self.use_camera_stamp:
            t_stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
            if 0.0 <= now_sec - t_stamp <= self.max_camera_delay:
                t_meas = t_stamp
        self.delay_stats.append(now_sec - t_meas)

        if not self.has_visual or self._camera_lost(now_sec):
            reinit = self.has_visual
            self.ekf.reset_pose(raw_x, raw_y, cam_yaw)
            self.fusion.reset(now_sec)
            self.has_visual = True
            if reinit:
                self.get_logger().warn('camera re-acquired: filter re-initialized')
        else:
            self._advance(now_sec)
            self.fusion.add(t_meas, 'cam', (raw_x, raw_y, cam_yaw, False))

        self.last_vis_time = now_sec
        self._publish_fused_state(now_sec)

    def timer_tick(self):
        if not self.has_visual:
            return
        now_sec = self._now_sec()
        if (now_sec - self.last_pub_time) >= 0.032:
            self._advance(now_sec)
            self._publish_fused_state(now_sec)

    def report(self):
        if self.delay_stats:
            d = np.array(self.delay_stats)
            self.delay_stats = []
            b = self.ekf.x
            self.get_logger().info(
                f'camera: {len(d) / 10.0:.1f} Hz, delay {1000 * np.median(d):.0f} ms (max {1000 * d.max():.0f}) | '
                f'gyro bias {b[6]:+.4f} rad/s | d = ({b[7]:+.3f}, {b[8]:+.3f}, {b[9]:+.3f}) | '
                f'accel bias ({b[10]:+.3f}, {b[11]:+.3f})'
            )

    def _publish_fused_state(self, now_sec: float):
        self.last_pub_time = now_sec
        stamp = self.get_clock().now().to_msg()

        imu_active = (self.last_imu_time is not None) and ((now_sec - self.last_imu_time) <= self.imu_timeout_sec)
        roll = self.imu_roll if imu_active else 0.0
        pitch = self.imu_pitch if imu_active else 0.0
        x, y, yaw, u, v, r = [float(val) for val in self.ekf.x[:6]]
        qw, qx, qy, qz = euler_to_quat(roll, pitch, yaw)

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
