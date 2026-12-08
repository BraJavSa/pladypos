#!/usr/bin/env python3
"""
identification_experiment.py
Open-loop experiments for the identification (program 'identification', ~7 min) and the validation (program
'validation', ~3 min) of the 3-DOF model of PlaDyPos, thrust curves included, over the whole command range.

Why (Dec 2026): the first runs reached |mu| = 0.5 forward and 0.76 reverse and moved along one body axis at a time.
The controllers saturate at |mu| = 1, the thrust is not mu|mu| (stage 3 of model_identification), and m11, m22 are
separated only by the coupling terms (m22 v r in surge, m11 u r in sway, (m22 - m11) u v in yaw), which need
motion along two axes at once. Blocks added: surge/sway/yaw up to |mu| = 1 (*_high), body-diagonal runs, turning
circles (surge + yaw, sway + yaw) and a stronger multisine.

Design:
- Command patterns with pure generalized forces (order RF, LF, RB, LB = Arduino channels 1-4), exact also when the
  forward and the reverse thrust differ:
    surge_front [1, 1, 0, 0]   m > 0: +x with the forward curve f(+m); m < 0: -x with the reverse curve f(-m)
    surge_rear  [0, 0, 1, 1]   m > 0: -x with f(+m);                   m < 0: +x with f(-m)
    surge_both  [1, 1, -1, -1], sway_both [-1, 1, -1, 1], yaw_both [-1, 1, 1, -1]  (+x, +y, +r for m > 0)
- Staircases (3 levels, 3 s each) along the arena diagonal, each followed by a coast-down with the thrusters at zero:
  the levels give the thrust curve per direction and pair, the coast-down gives the damping alone (no thrust), which
  separates thrust from damping. Consecutive runs go back and forth and start where the previous one ended.
- Yaw staircase with coast-downs, and a 45 s zero-mean multisine on the three axes at once on disjoint frequencies
  (0.05-1.5 Hz, |mu| <= 0.9): inertia, thruster lag, dead-zone crossings, coupling.
- High range (blocks surge_high, sway_high, yaw_high): staircases 0.60/0.80/1.00, 3 s per level, both pairs and
  both signs, each followed by a coast-down.
- Diagonal (block diagonal): one diagonal pair, [0, 1, -1, 0] (LF, RB) or [1, 0, 0, -1] (RF, LB), moves the
  vehicle at 45 deg in the body frame (u and v at once) with one thruster forward and one reverse; staircases
  0.30/0.60/0.90 with a weak heading hold (the yaw term is recorded with the commands).
- Turning circles (block turn): surge + yaw and sway + yaw at once, both directions.
- Validation: surge staircase + yaw sine, random commands |mu| <= 0.4 and |mu| <= 0.9, sway + yaw chirps
  0.05-1.0 Hz, a diagonal run and circles with other levels than the identification.
- Start: the commands begin when serial_bridge_node is subscribed to the commands, plus 1 s of zeros (in Dec 2026
  the first 2-3 s of commands of a new node did not reach the thrusters).
- Safety: a run ends when the predicted stop point (position + velocity * stop_time) gets within wall_margin +
  run_extra of the arena edge (the coast-down still fits); a slow PD brakes only if the coast-down would leave it.
  Without odometry for odom_timeout the thrusters stop.

Outputs: /usv5/pwm_out, /usv5/autonomous_active, /usv5/ident/segment (JSON of the active segment) and a CSV log. The
identification uses the raw camera pose /usv5/camera_pose (published by direct_usv_fusion.py on rawfie, bridged by
Zenoh) and the gyro, not /usv5/odometry/filtered (it already contains the model).
"""
import csv
import json
import math
import os
import time
from datetime import datetime
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32MultiArray, String

PATTERNS = {
    'surge_front': [1.0, 1.0, 0.0, 0.0],
    'surge_rear': [0.0, 0.0, 1.0, 1.0],
    'surge_both': [1.0, 1.0, -1.0, -1.0],
    'sway_both': [-1.0, 1.0, -1.0, 1.0],
    'yaw_both': [-1.0, 1.0, 1.0, -1.0],
    'diag_lf_rb': [0.0, 1.0, -1.0, 0.0],      # m > 0: body direction +45 deg (forward-right, FRD), LF forward, RB reverse
    'diag_rf_lb': [1.0, 0.0, 0.0, -1.0],      # m > 0: body direction -45 deg (forward-left), RF forward, LB reverse
}


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _share_file(name):
    here = Path(__file__).resolve()
    for p in (here.parent.parent.parent / 'config' / name, here.parent.parent.parent / 'share' / 'pladypos' / 'config' / name):
        if p.exists():
            return p
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory('pladypos')) / 'config' / name
    except Exception:
        return Path('/config') / name


class Thrusters:
    """Allocation matrix and thrust model f = k+- mu|mu| of config/thrusters_config.json (only used by the PD)."""

    def __init__(self):
        cfg = json.loads(_share_file('thrusters_config.json').read_text())
        c = cfg['thruster_curve']
        self.kp, self.kn = float(c['k_pos']), float(c['k_neg'])
        self.tmax, self.tmin = self.kp, -self.kn
        cols = []
        for t in cfg['thrusters']:
            a = math.radians(t['azimuth_deg'])
            x, y = t['position_body_m']['x'], t['position_body_m']['y']
            cols.append([math.cos(a), math.sin(a), x * math.sin(a) - y * math.cos(a)])
        self.B = np.array(cols).T
        self.BP = np.linalg.pinv(self.B)

    def mu_from_thrust(self, f):
        m = math.sqrt(max(f, 0.0) / self.kp) if f >= 0.0 else -math.sqrt(-f / self.kn)
        return float(np.clip(m, -1.0, 1.0))

    def mu_from_tau(self, tau):
        f = np.clip(self.BP @ np.asarray(tau, float), self.tmin, self.tmax)
        return [self.mu_from_thrust(v) for v in f]


def multisine(dur, freqs, amp, seed):
    """Zero-mean multisine at the given frequencies with random phases, peak normalized to amp."""
    rng = np.random.default_rng(seed)
    fr = np.asarray(freqs, float)
    ph = rng.uniform(0.0, 2.0 * math.pi, len(fr))
    tt = np.linspace(0.0, dur, int(dur * 100) + 1)
    s = np.sum(np.sin(2.0 * math.pi * fr[:, None] * tt[None, :] + ph[:, None]), axis=0)
    k = amp / np.max(np.abs(s))
    return lambda t: float(k * np.sum(np.sin(2.0 * math.pi * fr * t + ph)))


def smooth_random(dur, amp, bw, seed, n=4):
    """n independent zero-mean random signals, low-pass to ~bw Hz, bounded by amp (validation)."""
    rng = np.random.default_rng(seed)
    dt = 0.02
    N = int(dur / dt) + 2
    x = rng.normal(size=(N, n))
    a = math.exp(-2.0 * math.pi * bw * dt)
    for k in range(1, N):
        x[k] = a * x[k - 1] + (1.0 - a) * x[k]
    for k in range(1, N):                       # second pole: smoother
        x[k] = a * x[k - 1] + (1.0 - a) * x[k]
    x -= x.mean(0)
    x *= amp / np.max(np.abs(x), axis=0)
    return lambda t: x[min(int(t / dt), N - 1)].tolist()


class IdentificationExperiment(Node):
    def __init__(self):
        super().__init__('identification_experiment')
        P = self.declare_parameter
        P('program', 'identification')               # identification | validation
        P('blocks', '')                              # subset, e.g. 'curve,yaw' (empty: all)
        P('out_dir', '')
        P('odom_topic', '/usv5/odometry/filtered')
        P('camera_topic', '/usv5/camera_pose')
        P('pwm_topic', '/usv5/pwm_out')
        P('autonomous_topic', '/usv5/autonomous_active')
        # pool frame (experimental_tools/config/experiments.yaml): p_odom = origin + R(yaw) p_pool
        # pool frame of experiments.yaml (corners measured on 2026-12-08 with the tag fixed, 0.395 m)
        P('pool_origin', [-6.8515, -2.2826])
        P('pool_yaw_deg', -0.010)
        P('arena', [0.532, 9.258, 0.826, 9.096])     # xmin, xmax, ymin, ymax in the pool frame [m]
        P('wall_margin', 0.30)                       # the predicted stop point must stay this far inside the arena
        P('stop_time', 3.0)                          # stop distance = speed * stop_time (coast time constant ~3 s)
        P('run_extra', 0.40)                         # a run ends this much earlier, so its coast-down fits [m]
        P('end_margin', 0.0)                         # start points of the diagonal runs, distance to the arena
                                                     # walls [m]; 0: wall_margin + run_extra + 0.15
        P('room', 3.0)                               # a diagonal run starts where the vehicle is if it has this much
                                                     # diagonal ahead; otherwise at the end of the diagonal [m]
        P('odom_timeout', 0.3)
        P('actuator_nodes', ['serial_bridge_node', 'usv_sim'])   # the program starts when one of them listens
        P('warmup', 1.0)                             # ... plus this long of zero commands [s]
        P('rate', 30.0)
        g = lambda n: self.get_parameter(n).value
        self.program = str(g('program'))
        self.blocks = [b.strip() for b in str(g('blocks')).split(',') if b.strip()]
        self.ox, self.oy = [float(v) for v in g('pool_origin')]
        self.th = math.radians(float(g('pool_yaw_deg')))
        self.arena = [float(v) for v in g('arena')]
        self.wall_margin = float(g('wall_margin'))
        self.stop_time = float(g('stop_time'))
        self.run_extra = float(g('run_extra'))
        self.end_margin = float(g('end_margin')) or (self.wall_margin + self.run_extra + 0.15)
        self.room = float(g('room'))
        self.odom_timeout = float(g('odom_timeout'))
        self.dt = 1.0 / float(g('rate'))
        self.actuators = set(g('actuator_nodes'))
        self.warmup = float(g('warmup'))
        self.pwm_topic = str(g('pwm_topic'))
        self.t_linked = None

        out = str(g('out_dir')) or os.path.expanduser(
            f'~/experiments/{self.program}_{datetime.now().strftime("%Y%m%d_%H%M%S")}')
        self.out = Path(os.path.expanduser(out))
        self.out.mkdir(parents=True, exist_ok=True)

        self.thr = Thrusters()
        self.pwm_pub = self.create_publisher(Float32MultiArray, str(g('pwm_topic')), 10)
        self.auto_pub = self.create_publisher(Bool, str(g('autonomous_topic')), 10)
        self.seg_pub = self.create_publisher(String, '/usv5/ident/segment', 10)
        self.create_subscription(Odometry, str(g('odom_topic')), self._odom_cb, 10)
        self.create_subscription(PoseStamped, str(g('camera_topic')), self._vis_cb, 10)
        self.state = None            # x, y, psi, vx, vy, r (pool frame, world-axis velocity)
        self.t_odom = None
        self.n_vis = 0

        # geometry of the runs
        x0, x1, y0, y1 = self.arena
        self.center = np.array([(x0 + x1) / 2.0, (y0 + y1) / 2.0])
        A, C = np.array([x0, y0]), np.array([x1, y1])
        d = (C - A) / np.linalg.norm(C - A)
        self.diag_a, self.diag_c = A + self.end_margin * math.sqrt(2.0) * d, C - self.end_margin * math.sqrt(2.0) * d
        self.diag_psi = math.atan2(d[1], d[0])

        self.segments = self._program()
        self.room = min(self.room, float(np.linalg.norm(self.diag_c - self.diag_a)))
        total = sum(s['T'] + s['coast'] for s in self.segments)
        self.get_logger().info(
            f'{self.program}: {len(self.segments)} segments, {total:.0f} s of excitation and coast-down '
            f'(+ repositioning); diagonal {np.linalg.norm(self.diag_c - self.diag_a):.2f} m; output {self.out}')

        self.csv = open(self.out / f'{self.program}_log.csv', 'w', newline='')
        self.wr = csv.writer(self.csv)
        self.wr.writerow(['t', 'seg', 'name', 'phase', 'mu1', 'mu2', 'mu3', 'mu4', 'x', 'y', 'psi', 'vx', 'vy', 'r'])
        (self.out / f'{self.program}_segments.json').write_text(json.dumps(
            [{k: v for k, v in s.items() if not callable(v)} for s in self.segments], indent=1))

        self.i = 0
        self.phase = 'wait'
        self.t_phase = None
        self.t0 = time.monotonic()
        self.ref = None
        self.settled_since = None
        self.finished = False
        self.mu = [0.0] * 4
        self.psi_hold = None
        self.create_timer(self.dt, self.tick)
        self.create_timer(5.0, self._check_camera)

    # ------------------------------------------------------------------ program
    def _program(self):
        """Segments: start ('a'/'c' = ends of the diagonal, 'center', 'mid' = always the centre, 'here'), heading, run T with mu = fn(t), then a
        coast-down with the thrusters at zero. dir: +1 runs towards c, -1 towards a (diagonal runs)."""
        S = []
        ps = self.diag_psi
        PT = PATTERNS

        def stair(levels, dwell, pat):
            def f(t):
                k = min(int(t / dwell), len(levels) - 1)
                return [levels[k] * q for q in PT[pat]]
            return f

        def add(name, block, start, direction, psi, T, fn, coast, desc, hold=False):
            S.append(dict(name=name, block=block, start=start, dir=direction, psi=psi, T=T, fn=fn, coast=coast,
                          desc=desc, hold=hold))

        if self.program == 'identification':
            # surge staircases (3 s per level) along the diagonal + coast-down: forward and reverse curve of each pair.
            # The full command (|mu| = 1) is covered by the six joystick experiments of model_identification/.
            fwd, rev = [0.15, 0.30, 0.50], [-0.20, -0.40, -0.70]
            add('surge_front_fwd', 'surge', 'a', +1, ps, 9.0, stair(fwd, 3.0, 'surge_front'), 4.0,
                'front pair f(+m), m = 0.15/0.30/0.50')
            add('surge_front_rev', 'surge', 'c', -1, ps, 9.0, stair(rev, 3.0, 'surge_front'), 4.0,
                'front pair f(-m), m = 0.20/0.40/0.70')
            add('surge_rear_rev', 'surge', 'a', +1, ps, 9.0, stair(rev, 3.0, 'surge_rear'), 4.0,
                'rear pair f(-m), m = 0.20/0.40/0.70')
            add('surge_rear_fwd', 'surge', 'c', -1, ps, 9.0, stair(fwd, 3.0, 'surge_rear'), 4.0,
                'rear pair f(+m), m = 0.15/0.30/0.50')
            # sway staircases (body y along the diagonal) + coast-down
            add('sway_pos', 'sway', 'a', +1, ps - math.pi / 2.0, 6.0, stair([0.20, 0.45], 3.0, 'sway_both'), 4.0,
                'sway 0.20/0.45')
            add('sway_neg', 'sway', 'c', -1, ps - math.pi / 2.0, 6.0, stair([-0.20, -0.45], 3.0, 'sway_both'), 4.0,
                'sway -0.20/-0.45')
            # yaw: +0.20, +0.45, coast, -0.20, -0.45 (coast-down in between and at the end)
            yl = [(3.0, 0.20), (3.0, 0.45), (4.0, 0.0), (3.0, -0.20), (3.0, -0.45)]

            def yaw_seq(t):
                for d, m in yl:
                    if t < d:
                        return [m * q for q in PT['yaw_both']]
                    t -= d
                return [0.0] * 4
            add('yaw_steps', 'yaw', 'center', 0, ps, sum(d for d, _ in yl), yaw_seq, 4.0, 'yaw 0.20/0.45/0/-0.20/-0.45')
            # zero-mean multisine on the three axes at once, disjoint frequencies (0.05-1.5 Hz), |mu| <= 0.6
            fr = np.geomspace(0.05, 1.5, 24)
            sig = [multisine(45.0, fr[k::3], 0.36 if k < 2 else 0.32, seed=10 + k) for k in range(3)]

            def ms(t):
                mu = np.zeros(4)
                for f, pat in zip(sig, ('surge_both', 'sway_both', 'yaw_both')):
                    mu += f(t) * np.array(PT[pat])
                return np.clip(mu, -0.9, 0.9).tolist()
            add('multisine_3dof', 'multisine', 'here', 0, ps, 45.0, ms, 4.0,
                'surge, sway and yaw multisines on disjoint frequencies, 0.05-1.5 Hz, |mu| <= 0.9')
            # high range: 0.60/0.80/1.00 with each pair and both signs (forward and reverse curves up to |mu| = 1)
            hf, hr = [0.60, 0.80, 1.00], [-0.60, -0.80, -1.00]
            add('surge_front_fwd_high', 'surge_high', 'a', +1, ps, 9.0, stair(hf, 3.0, 'surge_front'), 4.0,
                'front pair f(+m), m = 0.60/0.80/1.00')
            add('surge_front_rev_high', 'surge_high', 'c', -1, ps, 9.0, stair(hr, 3.0, 'surge_front'), 4.0,
                'front pair f(-m), m = 0.60/0.80/1.00')
            add('surge_rear_rev_high', 'surge_high', 'a', +1, ps, 9.0, stair(hr, 3.0, 'surge_rear'), 4.0,
                'rear pair f(-m), m = 0.60/0.80/1.00')
            add('surge_rear_fwd_high', 'surge_high', 'c', -1, ps, 9.0, stair(hf, 3.0, 'surge_rear'), 4.0,
                'rear pair f(+m), m = 0.60/0.80/1.00')
            add('sway_pos_high', 'sway_high', 'a', +1, ps - math.pi / 2.0, 6.0, stair([0.65, 0.90], 3.0, 'sway_both'), 4.0,
                'sway 0.65/0.90')
            add('sway_neg_high', 'sway_high', 'c', -1, ps - math.pi / 2.0, 6.0, stair([-0.65, -0.90], 3.0, 'sway_both'),
                4.0, 'sway -0.65/-0.90')
            yh = [(3.0, 0.60), (3.0, 0.85), (4.0, 0.0), (3.0, -0.60), (3.0, -0.85)]

            def yaw_high(t):
                for d, m in yh:
                    if t < d:
                        return [m * q for q in PT['yaw_both']]
                    t -= d
                return [0.0] * 4
            add('yaw_steps_high', 'yaw_high', 'center', 0, ps, sum(d for d, _ in yh), yaw_high, 4.0,
                'yaw 0.60/0.85/0/-0.60/-0.85')
            # body-diagonal runs: u and v at once, one thruster forward and one reverse; heading at +-45 deg from the
            # arena diagonal so that the motion follows it
            dg = [0.30, 0.60, 0.90]
            add('diag_lf_rb_pos', 'diagonal', 'a', +1, ps - math.pi / 4.0, 9.0, stair(dg, 3.0, 'diag_lf_rb'), 4.0,
                'LF forward + RB reverse 0.30/0.60/0.90 (body +45 deg)', hold=True)
            add('diag_lf_rb_neg', 'diagonal', 'c', -1, ps - math.pi / 4.0, 9.0, stair([-m for m in dg], 3.0, 'diag_lf_rb'),
                4.0, 'LF reverse + RB forward 0.30/0.60/0.90 (body -135 deg)', hold=True)
            add('diag_rf_lb_pos', 'diagonal', 'a', +1, ps + math.pi / 4.0, 9.0, stair(dg, 3.0, 'diag_rf_lb'), 4.0,
                'RF forward + LB reverse 0.30/0.60/0.90 (body -45 deg)', hold=True)
            add('diag_rf_lb_neg', 'diagonal', 'c', -1, ps + math.pi / 4.0, 9.0, stair([-m for m in dg], 3.0, 'diag_rf_lb'),
                4.0, 'RF reverse + LB forward 0.30/0.60/0.90 (body 135 deg)', hold=True)
            # turning circles: surge + yaw (m11 u r in sway) and sway + yaw (m22 v r in surge), both directions
            for nm, pat, a_lin, a_yaw in (('turn_surge_ccw', 'surge_both', 0.45, 0.25), ('turn_surge_cw', 'surge_both', 0.45, -0.25),
                                          ('turn_sway_ccw', 'sway_both', 0.45, 0.25), ('turn_sway_cw', 'sway_both', 0.45, -0.25)):
                add(nm, 'turn', 'mid', 0, ps, 10.0,
                    (lambda p_, l_, y_: (lambda t: [l_ * a + y_ * b for a, b in zip(PT[p_], PT['yaw_both'])]))(pat, a_lin, a_yaw),
                    4.0, f'{pat} {a_lin:.2f} + yaw_both {a_yaw:+.2f}')
        elif self.program == 'validation':
            fy = lambda t: 0.20 * math.sin(2.0 * math.pi * 0.15 * t)
            st = stair([0.25, 0.40], 5.0, 'surge_front')
            add('val_surge_yaw', 'surge', 'a', +1, ps, 10.0,
                lambda t: [b + fy(t) * q for b, q in zip(st(t), PT['yaw_both'])], 4.0,
                'front pair 0.25/0.40 + yaw sine 0.20 at 0.15 Hz')
            add('val_random', 'random', 'center', 0, ps, 30.0, smooth_random(30.0, 0.40, 0.4, seed=7), 4.0,
                'independent random commands |mu| <= 0.40 (T1 range)')

            def chirp(t, f0=0.05, f1=1.0, T=25.0):
                return math.sin(2.0 * math.pi * (f0 * t + 0.5 * (f1 - f0) / T * t * t))
            add('val_chirp', 'chirp', 'here', 0, ps, 25.0,
                lambda t: [0.30 * chirp(t) * a + 0.25 * chirp(t + 7.0) * b
                           for a, b in zip(PT['sway_both'], PT['yaw_both'])], 4.0,
                'sway + yaw chirps 0.05-1.0 Hz')
            add('val_random_high', 'random', 'center', 0, ps, 25.0, smooth_random(25.0, 0.90, 0.4, seed=11), 4.0,
                'independent random commands |mu| <= 0.90')
            add('val_diag', 'diagonal', 'a', +1, ps - math.pi / 4.0, 8.0,
                lambda t: [0.75 * a + 0.15 * math.sin(2.0 * math.pi * 0.2 * t) * b
                           for a, b in zip(PT['diag_lf_rb'], PT['yaw_both'])], 4.0,
                'LF forward + RB reverse 0.75 + yaw sine 0.15 at 0.2 Hz')
            add('val_turn', 'turn', 'mid', 0, ps, 12.0,
                lambda t: [0.30 * a + 0.35 * b - 0.20 * c for a, b, c in zip(PT['surge_both'], PT['sway_both'], PT['yaw_both'])],
                4.0, 'surge 0.30 + sway 0.35 + yaw -0.20 (drifting circle)')
        else:
            raise ValueError(f'unknown program {self.program}')
        if self.blocks:
            S = [s for s in S if s['block'] in self.blocks]
        return S

    # ------------------------------------------------------------------ io
    def _odom_cb(self, msg):
        p, q, tw = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
        dx, dy = p.x - self.ox, p.y - self.oy
        c, s = math.cos(self.th), math.sin(self.th)
        x, y = c * dx + s * dy, -s * dx + c * dy
        psi = wrap(yaw_of(q) - self.th)
        u, v, r = tw.linear.x, tw.linear.y, tw.angular.z
        cp, sp = math.cos(psi), math.sin(psi)
        self.state = (x, y, psi, cp * u - sp * v, sp * u + cp * v, r)
        self.t_odom = time.monotonic()

    def _vis_cb(self, _msg):
        self.n_vis += 1

    def _check_camera(self):
        if self.n_vis == 0:
            self.get_logger().warn('no /usv5/camera_pose: deploy the current direct_usv_fusion.py on rawfie, the '
                                   'identification needs the raw camera pose', throttle_duration_sec=30.0)
        self.n_vis = 0

    def _send(self, mu):
        self.mu = [float(np.clip(m, -1.0, 1.0)) for m in mu]
        self.auto_pub.publish(Bool(data=True))
        self.pwm_pub.publish(Float32MultiArray(data=self.mu))

    def _announce(self, phase):
        seg = self.segments[self.i] if self.i < len(self.segments) else {}
        info = {k: v for k, v in seg.items() if not callable(v)}
        info.update(index=self.i, phase=phase, t=time.monotonic() - self.t0)
        self.seg_pub.publish(String(data=json.dumps(info)))
        self.get_logger().info(f'[{self.i + 1}/{len(self.segments)}] {seg.get("name", "")}: {phase}')

    def _ready(self):
        """Zeros until a thruster node listens to the commands, then `warmup` s more."""
        if self.t_linked is not None and time.monotonic() - self.t_linked >= self.warmup:
            return True
        self._send([0.0] * 4)
        if self.t_linked is None:
            names = {i.node_name for i in self.get_subscriptions_info_by_topic(self.pwm_topic)}
            if names & self.actuators:
                self.t_linked = time.monotonic()
                self.get_logger().info(f'thrusters linked ({", ".join(sorted(names & self.actuators))}), '
                                       f'start in {self.warmup:.1f} s')
            else:
                self.get_logger().warn(f'waiting for {"/".join(sorted(self.actuators))} on {self.pwm_topic}',
                                       throttle_duration_sec=2.0)
        return False

    def _set_phase(self, phase):
        if phase == 'run':
            self.psi_hold = None
        self.phase = phase
        self.t_phase = time.monotonic()
        self._announce(phase)

    # ------------------------------------------------------------------ safety
    def _outside(self, px, py, m):
        """How far (px, py) is outside the arena shrunk by m (negative: inside) [m]."""
        x0, x1, y0, y1 = self.arena
        return max(x0 + m - px, px - (x1 - m), y0 + m - py, py - (y1 - m))

    def _stop_point_inside(self, extra=0.0):
        """False when the predicted stop point is outside the shrunk arena and the vehicle moves towards the wall."""
        x, y, _, vx, vy, _ = self.state
        m = self.wall_margin + extra
        d_stop = self._outside(x + vx * self.stop_time, y + vy * self.stop_time, m)
        return d_stop <= 0.0 or d_stop <= self._outside(x, y, m)

    # ------------------------------------------------------------------ PD (repositioning and braking)
    def _pd(self, goal, psi_goal):
        x, y, psi, vx, vy, r = self.state
        if self.ref is None:
            self.ref = np.array([x, y, psi])
        # rate-limited reference towards the goal (0.30 m/s, 0.30 rad/s)
        d = np.array(goal) - self.ref[:2]
        n = np.linalg.norm(d)
        vref = np.zeros(2)
        if n > 1e-6:
            stepn = min(n, 0.30 * self.dt)
            self.ref[:2] += d / n * stepn
            vref = d / n * 0.30 if n > 0.30 * self.dt else np.zeros(2)
        dpsi = wrap(psi_goal - self.ref[2])
        self.ref[2] = wrap(self.ref[2] + float(np.clip(dpsi, -0.30 * self.dt, 0.30 * self.dt)))
        ex, ey = self.ref[0] - x, self.ref[1] - y
        Fw = np.array([6.0 * ex + 20.0 * (vref[0] - vx), 6.0 * ey + 20.0 * (vref[1] - vy)])
        nF = np.linalg.norm(Fw)
        if nF > 4.0:
            Fw *= 4.0 / nF
        cp, sp = math.cos(psi), math.sin(psi)
        tau = [cp * Fw[0] + sp * Fw[1], -sp * Fw[0] + cp * Fw[1],
               float(np.clip(4.0 * wrap(self.ref[2] - psi) - 3.0 * r, -1.5, 1.5))]
        self._send(self.thr.mu_from_tau(tau))
        pos_err = math.hypot(goal[0] - x, goal[1] - y)
        return pos_err, abs(wrap(psi_goal - psi)), math.hypot(vx, vy), abs(r)

    # ------------------------------------------------------------------ main loop
    def tick(self):
        if self.finished:
            return
        if self.state is None or time.monotonic() - self.t_odom > self.odom_timeout:
            self._send([0.0] * 4)
            if self.state is not None:
                self.get_logger().warn('no odometry: thrusters stopped', throttle_duration_sec=1.0)
            return
        if self.i >= len(self.segments):
            self._send([0.0] * 4)
            self.get_logger().info(f'{self.program} finished in {time.monotonic() - self.t0:.0f} s; log in {self.out}')
            self.finished = True
            self.csv.close()
            return
        if not self._ready():
            return
        seg = self.segments[self.i]
        now = time.monotonic()
        if self.phase == 'wait':
            self.ref = None
            self.settled_since = None
            self.goal = self._start_point(seg)
            self._set_phase('reposition' if self.goal is not None else 'run')

        if self.phase in ('reposition', 'brake'):
            psi_goal = seg['psi'] if self.phase == 'reposition' else self.state[2]
            e_p, e_psi, sp, r = self._pd(self.goal, psi_goal)
            if self.phase == 'brake':
                if sp < 0.05 and r < 0.05:
                    self._next()
            else:
                ok = e_p < 0.20 and e_psi < math.radians(8.0) and sp < 0.03 and r < 0.04
                self.settled_since = (self.settled_since or now) if ok else None
                if self.settled_since and now - self.settled_since > 0.5:
                    self._set_phase('run')
                elif now - self.t_phase > 25.0:
                    self.get_logger().warn('start pose not reached in 25 s: running from here')
                    self._set_phase('run')
        elif self.phase == 'run':
            t = now - self.t_phase
            if t >= seg['T']:
                self._set_phase('coast')
            elif not self._stop_point_inside(self.run_extra):
                self.get_logger().info('stop point near the wall: run ended, coasting')
                self._set_phase('coast')
            else:
                mu = np.array(seg['fn'](t), float)
                if seg.get('hold'):      # weak heading hold on the yaw pattern (recorded with the commands)
                    if self.psi_hold is None:
                        self.psi_hold = self.state[2]
                    dy = float(np.clip(1.0 * wrap(self.psi_hold - self.state[2]) - 0.5 * self.state[5], -0.25, 0.25))
                    mu = mu + dy * np.array(PATTERNS['yaw_both'])
                self._send(mu.tolist())
        if self.phase == 'coast':
            # coast-down with the thrusters at zero
            self._send([0.0] * 4)
            t = now - self.t_phase
            x, y, _, vx, vy, r = self.state
            if not self._stop_point_inside():
                self.goal = np.clip(np.array([x, y]), np.array(self.arena[0::2]) + 0.5,
                                    np.array(self.arena[1::2]) - 0.5)
                self.ref = None
                self._set_phase('brake')
            elif t >= seg['coast'] or (t > 2.0 and math.hypot(vx, vy) < 0.01 and abs(r) < 0.01):
                self._next()
        if self.phase != 'wait' and self.i < len(self.segments):
            self.wr.writerow([f'{now - self.t0:.3f}', self.i, seg['name'], self.phase, *[f'{m:.4f}' for m in self.mu],
                              *[f'{v:.4f}' for v in self.state]])

    def _start_point(self, seg):
        """Goal of the repositioning, or None to start here."""
        st = seg['start']
        if st == 'center':
            # stay where the vehicle is if it is well inside the arena
            return None if self._outside(self.state[0], self.state[1], 1.2) <= 0.0 else self.center.tolist()
        if st == 'mid':
            # circles: always from the centre of the arena (they need room on every side)
            return None if math.hypot(*(np.array(self.state[:2]) - self.center)) < 0.4 else self.center.tolist()
        if st == 'here':
            return None if self._outside(self.state[0], self.state[1], 1.0) <= 0.0 else self.center.tolist()
        # diagonal run: start at the projection of the vehicle on the diagonal if it leaves `room` ahead
        a, c = self.diag_a, self.diag_c
        L = float(np.linalg.norm(c - a))
        d = (c - a) / L
        s = float(np.dot(np.array(self.state[:2]) - a, d))
        s = min(max(s, 0.0), L - self.room) if seg['dir'] > 0 else max(min(s, L), self.room)
        return (a + s * d).tolist()

    def _next(self):
        self.i += 1
        self.phase = 'wait'

    def stop(self):
        for _ in range(5):
            self.pwm_pub.publish(Float32MultiArray(data=[0.0] * 4))
            self.auto_pub.publish(Bool(data=False))
            time.sleep(0.02)
        try:
            self.csv.close()
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = IdentificationExperiment()
    try:
        while rclpy.ok() and not node.finished:      # the launch shuts down when this process ends
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
