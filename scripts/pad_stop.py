#!/usr/bin/env python3
"""Emergency stop for self-driving runs, started by event2_run.sh: ANY button on the gamepad stops the robot at once.
Presses before the robot moves (and in its first second) are ignored: people press twice to start it.

    pad_stop.py <process group of the driving programs>
Kills the program that sends drive commands, then sends "stop" for a second. Exits 0 when pressed, 3 without a gamepad.
"""
import glob, os, signal, struct, subprocess, sys, time
import rclpy
from geometry_msgs.msg import Twist

group = sys.argv[1]; dev = next(iter(sorted(glob.glob("/dev/input/js*"))), "")
if len(sys.argv) > 2 and sys.argv[2].startswith("/"): dev = sys.argv[2]                # for tests
try: fd = os.open(dev, os.O_RDONLY | os.O_NONBLOCK)
except OSError: sys.exit(3)
if group == "check": sys.exit(0)
rclpy.init(args=sys.argv); n = rclpy.create_node("pad_stop"); pub = n.create_publisher(Twist, "/cmd_vel", 10); moved = [time.time() - 2 if "--calib" in sys.argv else 0.0]      # the calibration drives the motors directly, without /cmd_vel
def on_cmd(m):
    if not moved[0] and (m.linear.x or m.angular.z): moved[0] = time.time()
n.create_subscription(Twist, "/cmd_vel", on_cmd, 10)
while True:
    if not moved[0]: rclpy.spin_once(n, timeout_sec=0)
    try: e = os.read(fd, 8)
    except BlockingIOError: time.sleep(.01); continue
    except OSError: e = b""
    if len(e) < 8: print("WARNING: the gamepad is gone. Only Ctrl+C stops the robot now.", flush=True); sys.exit(3)
    _, val, kind, _ = struct.unpack("IhBB", e)
    if kind == 1 and val and moved[0] and time.time() - moved[0] > 1: break                                                         # a real press, not the state at start-up
subprocess.run(["pkill", "-KILL", "-g", group, "-f", "controller_node|robot_characterise"])
t = time.time()
while time.time() - t < 1: pub.publish(Twist()); time.sleep(.02)
print("STOPPED by the gamepad", flush=True)
