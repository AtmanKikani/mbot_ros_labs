#!/usr/bin/env python3
"""
IMU calibration recorder: static noise, yaw-poster spins and tape-measured straights.

Records the raw time series (every /imu, /odom, /gyrodom, /motor_vel, /encoders and
/battery_adc message, plus the commands sent) for each trial, together with the
ground truth you type in. All analysis happens offline in analyze_imu.py, so nothing
recorded here depends on a calibration guess.

Modes (one session folder per run, under ~/mbot_ros_labs/Competition/imu_cal/):
  static    Robot still on the floor for --duration s. Gives gyro and accel bias,
            white noise, Allan deviation (bias stability) and the message rates.
  spin      Robot on the yaw poster. Spins --turns full turns at each rate in --rates,
            CCW and CW. You type the poster reading before and after each trial.
            Gives the gyro scale factor and the wheel-odometry heading error per turn.
  straight  Robot on a tape line. Drives --dist m with each v:accel:decel profile,
            alternating forward and backward. You type where two marks on the robot
            ended up. Gives distance scale, heading drift on straights and braking slip.

Every trial has still windows before and after the motion (--still s). They let the
analysis estimate the gyro bias at that moment, which is subtracted from the spin.

Besides the CSVs, each session records a ros2 bag (mcap) of every topic except the lidar
(/scan) and camera images, in <session>/bag. Use --no-bag to skip it, --with-camera to
keep camera topics (they are large: ~25 MB/s raw).
Needs firmware with /imu_mag (magnetometer, uT in CSV) and /imu_rv (mag-fused orientation);
it warns and carries on without them on older firmware.

Positive yaw = counter-clockwise viewed from above (ROS convention).

Usage:
  python3 imu_calibration.py static --duration 1200
  python3 imu_calibration.py spin --rates 0.5,1.5,3.0 --turns 3
  python3 imu_calibration.py straight --dist 2.0 --mark-sep 0.15 --front-to-axle 0.10
"""
import argparse
import csv
import json
import math
import os
import signal
import subprocess
import threading
import time
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, MagneticField
from std_srvs.srv import Trigger
from mbot_interfaces.msg import MotorVelocity, Encoders, BatteryADC

OUT_ROOT = os.path.expanduser('~/mbot_ros_labs/Competition/imu_cal')
FW_DIR = os.path.expanduser('~/mbot_firmware_ros')
GYRO_LIMIT = 4.36  # rad/s: the firmware sets the BHI160 gyro range to 250 deg/s

# Columns of each stream's CSV. t_rx = Pi monotonic receive time (s);
# stamp = header stamp (s, micro-ROS synced clock), when the message has one.
COLUMNS = {
    'imu': ['t_rx', 'stamp', 'gx', 'gy', 'gz', 'ax', 'ay', 'az', 'qw', 'qx', 'qy', 'qz'],
    'odom': ['t_rx', 'stamp', 'x', 'y', 'yaw', 'vx', 'wz'],
    'gyrodom': ['t_rx', 'stamp', 'x', 'y', 'yaw', 'vx', 'wz'],
    'motor_vel': ['t_rx', 'wl', 'wr'],
    'encoders': ['t_rx', 'stamp', 'dl', 'dr', 'delta_time_us'],
    'battery': ['t_rx', 'stamp', 'volts'],
    'mag': ['t_rx', 'stamp', 'mx', 'my', 'mz', 'status'],          # uT; BHI160 status 0..3
    'imu_rv': ['t_rx', 'stamp', 'qw', 'qx', 'qy', 'qz', 'acc'],    # mag-fused rotation vector
    'cmd': ['t_rx', 'v', 'w'],
    'events': ['t_rx', 'event'],
}


def stamp_s(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Recorder(Node):
    """Subscribes to everything and buffers rows while recording is on."""

    def __init__(self):
        super().__init__('imu_calibration')
        # Best effort matches the firmware's sensor topics and also receives from reliable
        # publishers (/odom). Deep history so a slow Python callback doesn't drop samples,
        # which would look like firmware drops in the rate analysis.
        qos = QoSProfile(depth=500, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.lock = threading.Lock()
        self.recording = False
        self.buf = {k: [] for k in COLUMNS}
        self.latest = {}          # latest odom state for the motion controller
        self.odom_yaw_unwrapped = None
        self._last_odom_yaw = None
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.reset_cli = self.create_client(Trigger, '/reset_odometry')
        self.create_subscription(Imu, '/imu', self._imu, qos)
        self.create_subscription(Odometry, '/odom', lambda m: self._odom('odom', m), qos)
        self.create_subscription(Odometry, '/gyrodom', lambda m: self._odom('gyrodom', m), qos)
        self.create_subscription(MotorVelocity, '/motor_vel', self._motor, qos)
        self.create_subscription(Encoders, '/encoders', self._enc, qos)
        self.create_subscription(BatteryADC, '/battery_adc', self._bat, qos)
        self.create_subscription(MagneticField, '/imu_mag', self._mag, qos)
        self.create_subscription(Imu, '/imu_rv', self._rv, qos)

    # ---- callbacks -------------------------------------------------------------------
    def _add(self, stream, row):
        if self.recording:
            self.buf[stream].append(row)

    def _imu(self, m):
        t = time.monotonic()
        with self.lock:
            g, a, q = m.angular_velocity, m.linear_acceleration, m.orientation
            self._add('imu', [t, stamp_s(m.header), g.x, g.y, g.z, a.x, a.y, a.z, q.w, q.x, q.y, q.z])
            self.latest['imu_t'] = t

    def _odom(self, name, m):
        t = time.monotonic()
        yaw = quat_to_yaw(m.pose.pose.orientation)
        with self.lock:
            p = m.pose.pose.position
            self._add(name, [t, stamp_s(m.header), p.x, p.y, yaw,
                             m.twist.twist.linear.x, m.twist.twist.angular.z])
            if name == 'odom':
                if self._last_odom_yaw is None:
                    self.odom_yaw_unwrapped = yaw
                else:
                    self.odom_yaw_unwrapped += wrap(yaw - self._last_odom_yaw)
                self._last_odom_yaw = yaw
                self.latest['odom'] = (t, p.x, p.y, self.odom_yaw_unwrapped)

    def _motor(self, m):
        with self.lock:
            self._add('motor_vel', [time.monotonic(), m.velocity[0], m.velocity[1]])

    def _enc(self, m):
        with self.lock:
            self._add('encoders', [time.monotonic(), stamp_s(m), m.delta_ticks[0],
                                   m.delta_ticks[1], m.delta_time])

    def _mag(self, m):
        f = m.magnetic_field
        with self.lock:
            self.latest['mag_t'] = time.monotonic()
            self._add('mag', [time.monotonic(), stamp_s(m.header), f.x * 1e6, f.y * 1e6, f.z * 1e6,
                              m.magnetic_field_covariance[0]])

    def _rv(self, m):
        q = m.orientation
        with self.lock:
            self.latest['rv_t'] = time.monotonic()
            self._add('imu_rv', [time.monotonic(), stamp_s(m.header), q.w, q.x, q.y, q.z,
                                 m.orientation_covariance[0]])

    def _bat(self, m):
        with self.lock:
            self.latest['battery'] = round(float(m.volts[3]), 3)
            self._add('battery', [time.monotonic(), stamp_s(m), float(m.volts[3])])

    # ---- helpers ---------------------------------------------------------------------
    def event(self, name):
        with self.lock:
            self._add('events', [time.monotonic(), name])

    def start(self):
        with self.lock:
            self.buf = {k: [] for k in COLUMNS}
            self.recording = True

    def stop(self):
        with self.lock:
            self.recording = False
            return self.buf

    def odom(self):
        with self.lock:
            return self.latest.get('odom')

    def send(self, v, w):
        t = Twist()
        t.linear.x = float(v)
        t.angular.z = float(w)
        self.cmd_pub.publish(t)
        with self.lock:
            self._add('cmd', [time.monotonic(), float(v), float(w)])

    def stop_motors(self, n=10):
        for _ in range(n):
            self.send(0.0, 0.0)
            time.sleep(0.02)

    def reset_odometry(self):
        if not self.reset_cli.wait_for_service(timeout_sec=3.0):
            print('[warn] /reset_odometry not available; analysis uses relative motion anyway')
            return
        fut = self.reset_cli.call_async(Trigger.Request())
        t0 = time.time()
        while not fut.done() and time.time() - t0 < 3.0:
            time.sleep(0.05)
        # The firmware resets its pose; our unwrapped yaw must restart from the new value.
        time.sleep(0.3)
        with self.lock:
            self._last_odom_yaw = None
            self.latest.pop('odom', None)   # wait for a post-reset message before moving


# ---- motion ---------------------------------------------------------------------------
def profile_speed(remaining, v_cmd, v_max, v_min, acc, dec, dt):
    """Trapezoid: accelerate at acc up to v_max, brake so v^2 = 2*dec*remaining."""
    v_brake = math.sqrt(2.0 * dec * max(remaining, 0.0))
    v_des = max(min(v_max, v_brake), v_min)
    if v_des > v_cmd:
        v_des = min(v_des, v_cmd + acc * dt)
    return v_des


def spin_by(node, angle, w_max, acc, dec, w_min=0.15, tol=math.radians(1.0)):
    """Rotate in place by `angle` rad, measured on /odom (ground truth comes from the poster)."""
    _, _, _, yaw0 = node.odom()
    direction = math.copysign(1.0, angle)
    w_cmd, dt = 0.0, 0.02
    timeout = 20.0 + abs(angle) / max(w_max, 0.1) * 2.0
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        _, _, _, yaw = node.odom()
        remaining = direction * (angle - (yaw - yaw0))
        if remaining <= tol:
            break
        w_cmd = profile_speed(remaining - tol, w_cmd, w_max, w_min, acc, dec, dt)
        node.send(0.0, direction * w_cmd)
        time.sleep(dt)
    else:
        print('  [warn] spin timed out')
    node.stop_motors()


def drive_by(node, dist, v_max, acc, dec, v_min=0.04, tol=0.003):
    """Drive straight (wz = 0, open loop on heading) by `dist` m along the start heading."""
    _, x0, y0, yaw0 = node.odom()
    direction = math.copysign(1.0, dist)
    ux, uy = math.cos(yaw0), math.sin(yaw0)
    v_cmd, dt = 0.0, 0.02
    timeout = 15.0 + abs(dist) / max(v_max, 0.05) * 2.0
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        _, x, y, _ = node.odom()
        s = (x - x0) * ux + (y - y0) * uy
        remaining = direction * (dist - s)
        if remaining <= tol:
            break
        v_cmd = profile_speed(remaining - tol, v_cmd, v_max, v_min, acc, dec, dt)
        node.send(direction * v_cmd, 0.0)
        time.sleep(dt)
    else:
        print('  [warn] drive timed out')
    node.stop_motors()


# ---- input helpers --------------------------------------------------------------------
def ask_float(prompt, default=None):
    while True:
        d = '' if default is None else f' [{default:g}]'
        s = input(f'{prompt}{d}: ').strip()
        if not s and default is not None:
            return default
        try:
            return float(s)
        except ValueError:
            print('   please type a number')


def ask_go(label):
    s = input(f'\n>> {label}\n   Enter = run, s = skip, q = quit: ').strip().lower()
    return {'': 'run', 's': 'skip', 'q': 'quit'}.get(s, 'run')


# ---- saving ---------------------------------------------------------------------------
def save_trial(folder, name, buf):
    os.makedirs(os.path.join(folder, name), exist_ok=True)
    counts = {}
    for stream, rows in buf.items():
        with open(os.path.join(folder, name, f'{stream}.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(COLUMNS[stream])
            w.writerows(rows)
        counts[stream] = len(rows)
    return counts


def append_trial_row(folder, row):
    path = os.path.join(folder, 'trials.csv')
    new = not os.path.exists(path)
    with open(path, 'a', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(row.keys()))
        if new:
            w.writeheader()
        w.writerow(row)


def git_rev(path):
    try:
        return subprocess.run(['git', '-C', path, 'describe', '--always', '--dirty'],
                              capture_output=True, text=True, timeout=5).stdout.strip()
    except Exception:
        return 'unknown'


def save_git_diff(path, out_file):
    """Uncommitted changes of a repo, so the session says exactly what source was used."""
    try:
        d = subprocess.run(['git', '-C', path, 'diff', 'HEAD'], capture_output=True, text=True, timeout=10).stdout
        if d:
            with open(out_file, 'w') as f:
                f.write(d)
    except Exception:
        pass


def start_bag(folder, with_camera):
    exclude = r'^/scan' + ('' if with_camera else r'|image|camera')
    cmd = ['ros2', 'bag', 'record', '--all-topics', '--exclude-regex', exclude, '-o', os.path.join(folder, 'bag'),
           '--disable-keyboard-controls']
    log = open(os.path.join(folder, 'bag_record.log'), 'w')
    # Own session, so the terminal's Ctrl-C reaches only this script; it stops the bag itself.
    # No stdin: ros2 bag's keyboard controls would otherwise steal the operator's typed ground truth.
    p = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    print(f'ros2 bag recording (all topics except {exclude}) -> {folder}/bag')
    return p


def stop_bag(p):
    if p is None or p.poll() is not None:
        return
    p.send_signal(signal.SIGINT)
    try:
        p.wait(timeout=20)
    except subprocess.TimeoutExpired:
        p.terminate()
        p.wait(timeout=5)


def run_trial(node, folder, name, still, motion):
    """Still window, motion, still window. Returns the per-stream sample counts."""
    node.start()
    node.event('still_pre_start')
    time.sleep(still)
    node.event('move_start')
    if motion is not None:
        motion()
    node.event('move_end')
    time.sleep(still)
    node.event('still_post_end')
    buf = node.stop()
    counts = save_trial(folder, name, buf)
    if counts['imu'] == 0 or counts['odom'] == 0:
        print(f'  [WARNING] no data recorded (imu {counts["imu"]}, odom {counts["odom"]})')
    return counts


# ---- modes ----------------------------------------------------------------------------
def mode_static(node, args, folder):
    print('\nSTATIC: robot on the floor, wheels free, nobody touching it or the table/floor nearby.')
    print(f'Recording {args.duration:.0f} s. Leave it alone until it says DONE.')
    if ask_go('static recording') != 'run':
        return
    node.start()
    node.event('static_start')
    t0 = time.monotonic()
    try:
        while time.monotonic() - t0 < args.duration:
            el = time.monotonic() - t0
            print(f'\r   {el:6.0f} / {args.duration:.0f} s', end='', flush=True)
            time.sleep(1.0)
    except KeyboardInterrupt:
        print('\n   stopped early; saving what was recorded')
    node.event('static_end')
    buf = node.stop()
    counts = save_trial(folder, 'static', buf)
    append_trial_row(folder, {'trial': 'static', 'mode': 'static',
                              'duration_s': round(time.monotonic() - t0, 1),
                              'battery_v': node.latest.get('battery', float('nan')),
                              **{f'n_{k}': v for k, v in counts.items()}})
    print(f'\nDONE. Samples: {counts}')


def mode_spin(node, args, folder):
    rates = [float(r) for r in args.rates.split(',')]
    for r in rates:
        if r > GYRO_LIMIT * 0.92:
            raise SystemExit(f'rate {r} rad/s is too close to the gyro range limit ({GYRO_LIMIT} rad/s)')
    plan = []
    for rep in range(args.repeats):
        for r in rates:
            for d in (+1, -1):
                plan.append((rep, r, d))
    print('\nSPIN: put the robot centred on the yaw poster. Positive = counter-clockwise.')
    print('Type the poster reading in degrees (signed, CCW positive) before and after each trial.')
    print('The robot does not have to be back on 0 between trials: the next start defaults to')
    print('the last end reading, so only correct it if you moved the robot.')
    prev_end = 0.0
    for i, (rep, rate, d) in enumerate(plan):
        name = f'spin_{i:02d}_{"ccw" if d > 0 else "cw"}_{rate:g}'
        label = f'{name}: {args.turns} turns {"CCW" if d > 0 else "CW"} at {rate:g} rad/s ' \
                f'(trial {i + 1}/{len(plan)})'
        go = ask_go(label)
        if go == 'quit':
            break
        if go == 'skip':
            continue
        start = ask_float('   poster reading NOW, before the spin (deg)', prev_end)
        angle = d * 2 * math.pi * args.turns
        counts = run_trial(node, folder, name, args.still,
                           lambda: spin_by(node, angle, rate, args.accel, args.decel))
        end = ask_float('   RECORD GROUND TRUTH NOW: poster reading after the spin (deg)')
        prev_end = end
        append_trial_row(folder, {'trial': name, 'mode': 'spin', 'rate': rate, 'direction': d,
                                  'turns': args.turns, 'accel': args.accel, 'decel': args.decel,
                                  'poster_start_deg': start, 'poster_end_deg': end,
                                  'battery_v': node.latest.get('battery', float('nan')),
                                  'n_imu': counts['imu'], 'n_odom': counts['odom']})
        print(f'   saved {name}  (imu {counts["imu"]}, odom {counts["odom"]} samples)')


def straight_truth_pose(xf, yf_cm, yr_cm, mark_sep, front_to_axle):
    """Axle-centre pose in the tape frame from the front mark position and both lateral offsets."""
    yf, yr = yf_cm / 100.0, yr_cm / 100.0
    th = math.atan2(yf - yr, mark_sep)
    return xf - front_to_axle * math.cos(th), yf - front_to_axle * math.sin(th), th


def mode_straight(node, args, folder):
    profiles = []
    for p in args.profiles.split(','):
        v, a, d = (float(x) for x in p.split(':'))
        profiles.append((v, a, d))
    mark_sep = args.mark_sep if args.mark_sep else ask_float('distance between the front and rear marks (m)')
    f2a = args.front_to_axle if args.front_to_axle is not None else \
        ask_float('distance from the front mark back to the wheel axle (m)')
    # Both are robot dimensions, so anything over 1 m was typed in mm (happened on 2026-12-13).
    if mark_sep > 1.0 or abs(f2a) > 1.0:
        raise SystemExit(f'--mark-sep {mark_sep} / --front-to-axle {f2a}: these are in METRES '
                         f'(e.g. 0.143, not 143). Rerun with metres.')
    plan = []
    for rep in range(args.repeats):
        for (v, a, d) in profiles:
            plan.append((rep, v, a, d))
    print('\nSTRAIGHT: lay a straight tape line on the floor with a tape measure along it.')
    print('Put a mark at the front centre and the rear centre of the robot, both over the line.')
    print('Positions: "along" = tape-measure reading at the FRONT mark (m).')
    print('           "lateral" = sideways offset of a mark from the line in cm,')
    print('           + = LEFT of the line when looking towards increasing tape numbers.')
    print('Trials alternate forward and backward, so the robot ends near where it started.')
    prev = (0.0, 0.0, 0.0)
    direction = +1
    for i, (rep, v, a, d) in enumerate(plan):
        name = f'straight_{i:02d}_{"fwd" if direction > 0 else "back"}_v{v:g}_a{a:g}_d{d:g}'
        go = ask_go(f'{name}: {args.dist:g} m {"forward" if direction > 0 else "BACKWARD"} '
                    f'at {v:g} m/s, accel {a:g}, decel {d:g} (trial {i + 1}/{len(plan)})')
        if go == 'quit':
            break
        if go == 'skip':
            continue
        print('   START position (Enter keeps the value in brackets):')
        xs = ask_float('     front mark along (m)', prev[0])
        yfs = ask_float('     front mark lateral (cm)', prev[1])
        yrs = ask_float('     rear mark lateral (cm)', prev[2])
        counts = run_trial(node, folder, name, args.still,
                           lambda: drive_by(node, direction * args.dist, v, a, d))
        print('   RECORD GROUND TRUTH NOW: END position')
        xe = ask_float('     front mark along (m)')
        yfe = ask_float('     front mark lateral (cm)')
        yre = ask_float('     rear mark lateral (cm)')
        prev = (xe, yfe, yre)
        p0 = straight_truth_pose(xs, yfs, yrs, mark_sep, f2a)
        p1 = straight_truth_pose(xe, yfe, yre, mark_sep, f2a)
        append_trial_row(folder, {'trial': name, 'mode': 'straight', 'direction': direction,
                                  'dist_cmd': direction * args.dist, 'v': v, 'accel': a, 'decel': d,
                                  'front_along_start_m': xs, 'front_lat_start_cm': yfs,
                                  'rear_lat_start_cm': yrs, 'front_along_end_m': xe,
                                  'front_lat_end_cm': yfe, 'rear_lat_end_cm': yre,
                                  'mark_sep_m': mark_sep, 'front_to_axle_m': f2a,
                                  'truth_x0': p0[0], 'truth_y0': p0[1], 'truth_th0': p0[2],
                                  'truth_x1': p1[0], 'truth_y1': p1[1], 'truth_th1': p1[2],
                                  'battery_v': node.latest.get('battery', float('nan')),
                                  'n_imu': counts['imu'], 'n_odom': counts['odom']})
        moved = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        print(f'   saved {name}: truth moved {moved:.3f} m, heading change '
              f'{math.degrees(p1[2] - p0[2]):+.2f} deg')
        direction = -direction


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='mode', required=True)
    s = sub.add_parser('static')
    s.add_argument('--duration', type=float, default=1200.0, help='seconds (Allan deviation wants >= 20 min)')
    s = sub.add_parser('spin')
    s.add_argument('--rates', default='0.5,1.5,3.0', help='comma-separated spin rates, rad/s')
    s.add_argument('--turns', type=int, default=3)
    s.add_argument('--repeats', type=int, default=1, help='repeat the whole rate x direction matrix')
    s.add_argument('--accel', type=float, default=4.0, help='rad/s^2')
    s.add_argument('--decel', type=float, default=4.0, help='rad/s^2')
    s.add_argument('--still', type=float, default=5.0, help='still window before and after, s')
    s = sub.add_parser('straight')
    s.add_argument('--dist', type=float, default=2.0, help='m per trial')
    s.add_argument('--profiles', default='0.3:0.5:0.5,0.6:1.0:1.0,0.8:1.5:3.0',
                   help='comma-separated v:accel:decel (m/s, m/s^2, m/s^2)')
    s.add_argument('--repeats', type=int, default=2)
    s.add_argument('--mark-sep', type=float, default=None, help='front-to-rear mark distance, m')
    s.add_argument('--front-to-axle', type=float, default=None, help='front mark to axle centre, m')
    s.add_argument('--still', type=float, default=5.0, help='still window before and after, s')
    for p in sub.choices.values():
        p.add_argument('--name', default='', help='suffix for the session folder')
        p.add_argument('--root', default=OUT_ROOT, help='parent folder for sessions')
        p.add_argument('--no-bag', action='store_true', help="don't record a ros2 bag")
        p.add_argument('--with-camera', action='store_true', help='also bag camera/image topics (large)')
    args = ap.parse_args()

    folder = os.path.join(os.path.expanduser(args.root), f'{datetime.now():%Y%m%d_%H%M%S}_{args.mode}'
                          + (f'_{args.name}' if args.name else ''))
    os.makedirs(folder, exist_ok=True)

    # Keep rclpy alive on Ctrl-C so the stop commands can still be published.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Recorder()
    th = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    th.start()
    bag = None

    try:
        print('Waiting for /odom and /imu...')
        t0 = time.monotonic()
        while (node.odom() is None or 'imu_t' not in node.latest) and time.monotonic() - t0 < 15:
            time.sleep(0.1)
        if node.odom() is None or 'imu_t' not in node.latest:
            raise SystemExit('No /odom or /imu: is the robot on and the micro-ROS agent running?')
        t1 = time.monotonic()
        while ('mag_t' not in node.latest or 'battery' not in node.latest) and time.monotonic() - t1 < 3:
            time.sleep(0.1)
        if 'mag_t' not in node.latest:
            print('[warn] no /imu_mag: firmware without the magnetometer streams; recording without them')
        if args.mode != 'static':
            node.reset_odometry()
            while node.odom() is None:
                time.sleep(0.05)
        meta = {'mode': args.mode, 'args': vars(args), 'started': datetime.now().isoformat(),
                'firmware_commit': git_rev(FW_DIR),
                'labs_commit': git_rev(os.path.dirname(os.path.abspath(__file__))),
                'battery_v_at_start': node.latest.get('battery'),
                'magnetometer': 'mag_t' in node.latest,
                # which image was flashed: the source diff can't tell (same source, build-time switch)
                'imu_rv_published': 'rv_t' in node.latest}
        save_git_diff(FW_DIR, os.path.join(folder, 'firmware_uncommitted.diff'))
        if not args.no_bag:
            bag = start_bag(folder, args.with_camera)
            time.sleep(3.0)   # let the recorder discover topics before the first trial
        with open(os.path.join(folder, 'meta.json'), 'w') as f:
            json.dump(meta, f, indent=2)
        print(f'Session folder: {folder}')
        print(f'Battery: {meta["battery_v_at_start"]} V')
        {'static': mode_static, 'spin': mode_spin, 'straight': mode_straight}[args.mode](node, args, folder)
    except KeyboardInterrupt:
        print('\nInterrupted: stopping motors. Trials already saved are kept.')
    finally:
        node.stop_motors()
        node.stop()
        stop_bag(bag)
        rclpy.try_shutdown()
        th.join(timeout=2.0)
    print(f'\nData in {folder}\nAnalyse with: python3 {os.path.dirname(os.path.abspath(__file__))}/analyze_imu.py {folder}')


if __name__ == '__main__':
    main()
