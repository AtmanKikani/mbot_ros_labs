#!/usr/bin/env python3
"""Firmware timing check (listen-only, 20 s): control-loop period from /encoders delta_time,
/imu unique-sample rate and gaps, /motor_vel receive rate. Run on each firmware to compare."""
import time, numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from mbot_interfaces.msg import Encoders, MotorVelocity
rclpy.init(); n = Node('timing_check')
q = QoSProfile(depth=500, reliability=ReliabilityPolicy.BEST_EFFORT)
E, I, M = [], [], []
n.create_subscription(Encoders, '/encoders', lambda m: E.append((m.delta_time, m.stamp.sec + m.stamp.nanosec*1e-9)), q)
n.create_subscription(Imu, '/imu', lambda m: I.append(m.header.stamp.sec + m.header.stamp.nanosec*1e-9), q)
n.create_subscription(MotorVelocity, '/motor_vel', lambda m: M.append(time.monotonic()), q)
t0 = time.monotonic()
while time.monotonic() - t0 < 20: rclpy.spin_once(n, timeout_sec=0.05)
e = np.array([x[0] for x in E]); print('encoders n', len(e), 'rate', len(e)/20, 'Hz; delta_time percentiles 1/5/50/95/99:', np.percentile(e,[1,5,50,95,99]).round(0), ' frac |dt-10000|>200us:', np.mean(np.abs(e-10000)>200).round(3))
s = np.unique(I); d = np.diff(s)*1e3; print('imu unique stamps', len(s), 'rate', round(len(s)/(s[-1]-s[0]),1), 'stamp gap ms percentiles 50/90/99/max', np.percentile(d,[50,90,99]).round(1), d.max().round(1))
print('motor_vel rx rate', round(len(M)/(M[-1]-M[0]),1))
