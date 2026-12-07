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
     mapped through the asymmetric Richards thrust curve and FRD allocation matrix B.
   - Smoothly bridges ~200-300 ms overhead camera hiccups without freezing or velocity spikes.
   - Halts velocity propagation if visual odometry is lost for > visual_timeout_sec (no unbounded drift).
2. Measurement Updates:
   - /usv5/imu/data (100 Hz): updates yaw rate r (and roll/pitch for 3D visualization).
   - /usv5/visual_odom (25 Hz, AprilTag): updates [x, y, psi] in NED/FRD with Joseph-form EKF update
     and innovation outlier gating.
3. Outputs:
   - /usv5/odometry/filtered (30 Hz + immediate on visual frame)
   - TF: odom -> usv5_odom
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
from geometry_msgs.msg import PoseStamped, TransformStamped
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
    """7-state NED/FRD Extended Kalman Filter: x = [x, y, psi, u, v, r, b_r] (includes online gyro yaw-rate bias)."""

    def __init__(self, model: dict, B: np.ndarray, richards: dict):
        self.p = model
        self.B = B
        self.richards = richards
        self.x = np.zeros(7, dtype=float)
        self.P = np.diag([0.5, 0.5, 0.5, 0.2, 0.2, 0.2, 0.05])

        # Process noise PSD (continuous-time Q, multiplied by dt in predict)
        # b_r random walk (0.005) tracks online gyro bias steps within ~2-3 s using camera yaw
        self.Q = np.diag([0.002, 0.002, 0.002, 0.12, 0.12, 0.25, 0.005])

        # Measurement noise covariances
        self.R_cam = np.diag([0.015 ** 2, 0.015 ** 2, 0.025 ** 2])   # AprilTag [x, y, psi]
        self.R_imu_r = 0.015 ** 2                                     # 100 Hz gyro r + b_r

        self.H_cam = np.zeros((3, 7), dtype=float)
        self.H_cam[0, 0] = 1.0
        self.H_cam[1, 1] = 1.0
        self.H_cam[2, 2] = 1.0

        self.H_r = np.zeros((1, 7), dtype=float)
        self.H_r[0, 5] = 1.0
        self.H_r[0, 6] = 1.0
        self.I7 = np.eye(7, dtype=float)

    def reset_pose(self, x: float, y: float, psi: float):
        self.x[:] = [x, y, normalize_angle(psi), 0.0, 0.0, 0.0, 0.0]
        self.P = np.diag([0.02, 0.02, 0.02, 0.10, 0.10, 0.10, 0.02])

    def tau_from_mu(self, mu) -> np.ndarray:
        f = np.array([_richards_thrust(float(np.clip(m, -1.0, 1.0)), self.richards) for m in mu], dtype=float)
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

        _, _, psi, u, v, r, _ = self.x
        c, s = math.cos(psi), math.sin(psi)

        # Continuous-time 3-DOF Fossen dynamics in NED/FRD
        du = (tau[0] + m2 * v * r - (xu + xuu * abs(u)) * u) / m1
        dv = (tau[1] - m1 * u * r - (yv + yvv * abs(v)) * v) / m2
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
        A = np.zeros((7, 7), dtype=float)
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

        F = self.I7 + A * dt
        self.P = F @ self.P @ F.T + self.Q * dt
        self.P = 0.5 * (self.P + self.P.T)

    def update_imu_r(self, r_meas: float):
        # z_imu = r + b_r
        y_innov = float(r_meas) - (self.x[5] + self.x[6])
        PHt = self.P[:, 5] + self.P[:, 6]
        S = float(PHt[5] + PHt[6] + self.R_imu_r)
        K = PHt / S
        self.x = self.x + K * y_innov
        self.x[2] = normalize_angle(self.x[2])
        self.x[6] = float(np.clip(self.x[6], -0.5, 0.5))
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
        self.declare_parameter('odom_topic', '/usv5/odometry/filtered')
        self.declare_parameter('frame_id', 'odom')
        self.declare_parameter('child_frame_id', 'usv5_odom')
        self.declare_parameter('imu_timeout_sec', 0.5)
        self.declare_parameter('pwm_timeout_sec', 0.5)
        self.declare_parameter('visual_timeout_sec', 1.5)
        # Filter tuning. Heading: the integrated gyro matches the camera heading within 0.004-0.014 rad over a whole
        # run once its bias is removed, so psi follows the gyro and the camera only corrects it (q_psi small, r_cam_psi
        # larger): heading noise ~0.40 of the raw camera noise instead of 0.64. Position: mild smoothing (noise 0.76
        # instead of 0.84 of the camera, observer 1.24 Hz). q_vel is NOT lowered: a model-weighted velocity
        # (q_vel 0.004) lags 45 deg at 0.4 Hz instead of 25 deg and the vehicle oscillated at 0.4 Hz (T1, Dec 2026).
        # Tuning of the first T1 run: q_pos 0.002, q_psi 0.002, q_vel 0.12, q_bias 0.005, r_cam_pos 0.015,
        # r_cam_psi 0.025.
        self.declare_parameter('q_pos', 0.0005)
        self.declare_parameter('q_psi', 0.0001)
        self.declare_parameter('q_vel', 0.12)
        self.declare_parameter('q_bias', 0.0005)
        self.declare_parameter('r_cam_pos', 0.020)
        self.declare_parameter('r_cam_psi', 0.030)
        # Scale of the identified damping (u, v, r). The model was identified at full thrust only; in T1 (Dec 2026)
        # the controller's integral term cancelled 69-83 % of the damping feedforward in every axis and run: at low
        # commands the vehicle needs 20-30 % of that damping. With the full damping the filter predicts too little
        # velocity and the camera keeps pulling the estimate forward (the vehicle ran ~4 cm ahead). [1, 1, 1] = model.
        self.declare_parameter('damping_scale', [0.30, 0.30, 0.25])

        self.visual_odom_topic = self.get_parameter('visual_odom_topic').value
        self.imu_topic = self.get_parameter('imu_topic').value
        self.pwm_topic = self.get_parameter('pwm_topic').value
        self.odom_topic = self.get_parameter('odom_topic').value
        self.frame_id = self.get_parameter('frame_id').value
        self.child_frame_id = self.get_parameter('child_frame_id').value
        self.imu_timeout_sec = float(self.get_parameter('imu_timeout_sec').value)
        self.pwm_timeout_sec = float(self.get_parameter('pwm_timeout_sec').value)
        self.visual_timeout_sec = float(self.get_parameter('visual_timeout_sec').value)

        model, richards, B = _load_vehicle_model()
        ds = [float(s) for s in self.get_parameter('damping_scale').value]
        model = dict(model)
        for keys, s in ((('Xu', 'Xuu'), ds[0]), (('Yv', 'Yvv'), ds[1]), (('Nr', 'Nrr'), ds[2])):
            for k in keys:
                model[k] *= s
        self.ekf = FossenEKF(model, B, richards)
        gp = lambda n: float(self.get_parameter(n).value)
        self.ekf.Q = np.diag([gp('q_pos'), gp('q_pos'), gp('q_psi'), gp('q_vel'), gp('q_vel'), 0.25, gp('q_bias')])
        self.ekf.R_cam = np.diag([gp('r_cam_pos') ** 2, gp('r_cam_pos') ** 2, gp('r_cam_psi') ** 2])

        self.odom_pub = self.create_publisher(Odometry, self.odom_topic, 10)
        # raw AprilTag pose (NED x, y, yaw; header = stamp of /usv5/visual_odom) for the model identification:
        # /usv5/visual_odom is not bridged by Zenoh, this topic is
        self.cam_pub = self.create_publisher(PoseStamped, '/usv5/camera_pose', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(Odometry, self.visual_odom_topic, self.visual_cb, 10)
        self.create_subscription(Imu, self.imu_topic, self.imu_cb, 20)
        self.create_subscription(Float32MultiArray, self.pwm_topic, self.pwm_cb, 10)

        self.has_visual = False
        self.last_vis_time = None
        self.last_predict_time = None
        self.last_pub_time = 0.0

        self.imu_roll = 0.0
        self.imu_pitch = 0.0
        self.last_imu_time = None

        self.last_tau = np.zeros(3, dtype=float)
        self.last_pwm_time = None

        self.create_timer(1.0 / 30.0, self.timer_tick)
        self.get_logger().info(
            "Fossen Model-Based 7-State EKF Fusion ready on server (NED/FRD, camera + IMU + /usv5/pwm_out); "
            f"q_pos {gp('q_pos'):g} q_psi {gp('q_psi'):g} q_vel {gp('q_vel'):g} q_bias {gp('q_bias'):g} "
            f"r_cam_pos {gp('r_cam_pos'):g} r_cam_psi {gp('r_cam_psi'):g} damping_scale {ds}"
        )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _active_tau(self, now_sec: float) -> np.ndarray:
        if self.last_pwm_time is not None and (now_sec - self.last_pwm_time) <= self.pwm_timeout_sec:
            return self.last_tau
        return np.zeros(3, dtype=float)

    def _predict_to(self, now_sec: float):
        if not self.has_visual:
            return
        if self.last_predict_time is None:
            self.last_predict_time = now_sec
            return
        # Avoid unbounded dead-reckoning if camera has been lost for too long
        if self.last_vis_time is not None and (now_sec - self.last_vis_time) > self.visual_timeout_sec:
            self.last_predict_time = now_sec
            return
        dt = now_sec - self.last_predict_time
        if dt > 1e-4:
            self.ekf.predict(dt, self._active_tau(now_sec))
            self.last_predict_time = now_sec

    def pwm_cb(self, msg: Float32MultiArray):
        if len(msg.data) >= 4:
            self.last_tau = self.ekf.tau_from_mu(msg.data[:4])
            self.last_pwm_time = self._now_sec()

    def imu_cb(self, msg: Imu):
        ori = msg.orientation
        if ori.w == 0.0 and ori.x == 0.0 and ori.y == 0.0 and ori.z == 0.0:
            return
        now_sec = self._now_sec()
        r_ang, p_ang, _ = quat_to_euler(ori.w, ori.x, ori.y, ori.z)
        self.imu_roll = r_ang
        self.imu_pitch = p_ang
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
            self.has_visual = True
            self.last_predict_time = now_sec
        else:
            reinit_ok = (self.last_vis_time is not None) and ((now_sec - self.last_vis_time) > self.visual_timeout_sec)
            self._predict_to(now_sec)
            self.ekf.update_camera(raw_x, raw_y, cam_yaw, reinit_ok=reinit_ok)

        self.last_vis_time = now_sec
        self._publish_fused_state(now_sec)

    def timer_tick(self):
        if not self.has_visual:
            return
        now_sec = self._now_sec()
        # Camera lost: the estimate is frozen, so stop publishing; the controller then stops the thrusters after its
        # odom_timeout instead of pushing on a stale pose (T1, Dec 2026: 1.5 s without tag, 11 cm jump on re-acquire).
        if self.last_vis_time is not None and (now_sec - self.last_vis_time) > self.visual_timeout_sec:
            return
        if (now_sec - self.last_pub_time) >= 0.032:
            self._predict_to(now_sec)
            self._publish_fused_state(now_sec)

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
