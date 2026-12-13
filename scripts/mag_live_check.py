#!/usr/bin/env python3
"""
Is there a working magnetometer? Records /imu_mag (and /imu gyro) for --duration s while you:
  0-20 s : rotate the robot slowly by hand through one full turn, flat on the floor
  20-35 s: hold a phone (speaker end) or a magnet 2-3 cm from the control board, then take it away
Prints the field range per axis, the horizontal circle radius, and the gyro-measured rotation.
A real magnetometer: |B| ~ 25-65 uT, the horizontal field traces a circle as the robot turns,
and the magnet changes the readings by tens to hundreds of uT.
"""
import argparse
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, MagneticField


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--duration', type=float, default=45.0)
    args = ap.parse_args()
    rclpy.init()
    n = Node('mag_live_check')
    q = QoSProfile(depth=200, reliability=ReliabilityPolicy.BEST_EFFORT)
    M, G = [], []
    n.create_subscription(MagneticField, '/imu_mag', lambda m: M.append(
        (time.monotonic(), m.magnetic_field.x * 1e6, m.magnetic_field.y * 1e6, m.magnetic_field.z * 1e6,
         m.magnetic_field_covariance[0])), q)
    n.create_subscription(Imu, '/imu', lambda m: G.append(
        (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.angular_velocity.z)), q)
    t0 = time.monotonic()
    last = -1
    print('0-20 s: ROTATE the robot slowly by hand, one full turn.  20-35 s: phone/magnet near the board.')
    while time.monotonic() - t0 < args.duration:
        rclpy.spin_once(n, timeout_sec=0.05)
        el = int(time.monotonic() - t0)
        if el != last:
            last = el
            cue = 'ROTATE' if el < 20 else ('MAGNET near board' if el < 35 else 'remove magnet, hold still')
            cur = f'  mag ({M[-1][1]:7.1f},{M[-1][2]:7.1f},{M[-1][3]:7.1f}) uT status {M[-1][4]:.0f}' if M else '  no /imu_mag yet'
            print(f'\r{el:3d} s  {cue:<28}{cur}', end='', flush=True)
    print()
    if not M:
        raise SystemExit('No /imu_mag messages received.')
    m = np.array(M)
    t = m[:, 0] - t0
    for name, sel in [('rotation 0-20 s', t < 20), ('magnet 20-35 s', (t >= 20) & (t < 35)), ('after 35 s', t >= 35)]:
        if not sel.any():
            continue
        a = m[sel]
        B = np.linalg.norm(a[:, 1:4], axis=1)
        print(f'{name:<16} min {a[:, 1:4].min(0).round(1)}  max {a[:, 1:4].max(0).round(1)} uT  '
              f'|B| mean {B.mean():.1f}  range {np.ptp(B):.1f}  status {sorted(set(a[:, 4].astype(int)))}')
    rot = m[t < 20]
    if len(rot) > 10:
        xy = rot[:, 1:3]
        A = np.c_[2 * xy, np.ones(len(xy))]
        c, *_ = np.linalg.lstsq(A, (xy ** 2).sum(1), rcond=None)
        r = np.sqrt(c[2] + c[0] ** 2 + c[1] ** 2)
        print(f'horizontal field during rotation: circle centre ({c[0]:.1f}, {c[1]:.1f}) uT, radius {r:.1f} uT')
    if len(G) > 10:
        g = np.array(sorted(G))
        sel = g[:, 0] - g[0, 0] < 20
        turned = np.degrees(np.sum(0.5 * (g[1:, 1] + g[:-1, 1])[sel[1:]] * np.diff(g[:, 0])[sel[1:]]))
        print(f'gyro says the robot turned {turned:+.0f} deg in the first 20 s')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
