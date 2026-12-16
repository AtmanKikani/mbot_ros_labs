#!/usr/bin/env python3
"""Drive the robot with a USB gamepad (PS2 pad with USB adapter, PS3/PS4, Xbox, generic). No extra packages needed.

    python3 gamepad_drive.py --test     show what the pad does, send nothing
    python3 gamepad_drive.py            HOLD any shoulder button (L1, L2, R1, R2) and push the LEFT stick
Letting go of the shoulder button stops the robot. So does unplugging the pad, losing its Bluetooth link, or Ctrl+C.
The line at the bottom shows speed, battery and which tags the camera has read so far.
First time on this Pi: sudo usermod -aG input $USER, then log in again.
"""
import argparse, fcntl, glob, os, re, shutil, signal, struct, subprocess, sys, time
import rclpy, rclpy.signals
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.utilities import remove_ros_args

p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); A = p.add_argument
A("--speed", type=float, default=.25, help="m/s at full stick"); A("--turn", type=float, default=1.2, help="rad/s at full stick")
A("--test", action="store_true", help="send nothing"); A("--device", default=""); A("--sensors", default=""); A("--bluetooth", action="store_true", help="treat --device as a Bluetooth pad (for tests)"); A("--hold", type=int, nargs="+", help="button numbers that allow driving (default: the shoulder buttons)")
a = p.parse_args(remove_ros_args(sys.argv)[1:])

dev = a.device or next(iter(sorted(glob.glob("/dev/input/js*"))), "")
if not dev: sys.exit("No gamepad found (no /dev/input/js*). Plug its USB receiver into the Pi and switch the pad on.")
try: fd = os.open(dev, os.O_RDONLY | os.O_NONBLOCK)
except PermissionError: sys.exit(f"No permission to read {dev}. Run once: sudo usermod -aG input $USER   then open a new SSH session and try again.")
try: b = bytearray(64); fcntl.ioctl(fd, 0x80006a13 + (64 << 16), b); name = b.split(b"\0")[0].decode()
except OSError: name = "unknown"
# Button numbers differ between pads, so ask the driver which ones are L1 R1 L2 R2
NAMES = dict(zip(range(0x130, 0x13f), "A B C X Y Z L1 R1 L2 R2 select start mode L3 R3".split())); label = {}
try:
    b = bytearray(1024); fcntl.ioctl(fd, 0x84006a34, b); label = {i: NAMES[c] for i, c in enumerate(struct.unpack("512H", b)) if c in NAMES}
except OSError: pass
hold_on = set(a.hold or [i for i, x in label.items() if x in ("L1", "R1", "L2", "R2")] or [4, 5, 6, 7])

# A PS3/PS4 pad's motion sensors never stand still, so silence means that the Bluetooth link is gone. Without this check
# Linux keeps reporting the last stick position until the link times out, and the robot would drive on.
sens = None
for q in [a.sensors] if a.sensors else [f"/dev/input/{x.split('/')[4]}" for x in glob.glob("/sys/class/input/event*/device/name") if re.search("Motion Sensors|IMU", open(x).read())]:
    try: sens = os.open(q, os.O_RDONLY | os.O_NONBLOCK)
    except OSError: pass

# Pads without working motion sensors: over Bluetooth, stop after 1.5 s without any change of stick or buttons (a held stick
# normally trembles a little). On a cable, unplugging is noticed at once.
try: wireless = a.bluetooth or open(f"/sys/class/input/{os.path.basename(dev)}/device/id/bustype").read().strip() == "0005"
except OSError: wireless = a.bluetooth
# Bluetooth itself only gives up after 20 s by default. If that was set to 2 s (needs sudo), the wait for changes isn't needed.
link = "not needed on a cable." if not wireless and sens is None else "on."
if wireless and sens is None and not a.bluetooth:
    mac = open(f"/sys/class/input/{os.path.basename(dev)}/device/uniq").read().strip().upper()
    m = re.search(r"\(([\d.]+) msec", subprocess.run(["hcitool", "lst", mac], capture_output=True, text=True).stdout)
    if m and float(m[1]) <= 2500: wireless = False; link = "on (the Pi drops a lost link after %.0f s)." % (float(m[1]) / 1000)
    else: link = f"on, but the robot stops when stick and buttons don't change for 1.5 s.\n  To avoid those stops, run once per connection: sudo hcitool lst {mac} 3200"

# ROS would close the connection on Ctrl+C before the stop command is sent, so handle the signals here
rclpy.init(args=sys.argv, signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
def stop(*_): raise KeyboardInterrupt
for x in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP): signal.signal(x, stop)
n = Node("gamepad_drive"); pub = None if a.test else n.create_publisher(Twist, "/cmd_vel", 10)
tags, info = {}, {"battery": 0.0, "slam": "-"}
def on_tags(m):
    for d in m.detections: tags[d.id] = tags.get(d.id, 0) + 1
try:
    from apriltag_msgs.msg import AprilTagDetectionArray; from mbot_interfaces.msg import BatteryADC; from std_msgs.msg import String
    n.create_subscription(AprilTagDetectionArray, "/detections", on_tags, 10)
    n.create_subscription(BatteryADC, "/battery_adc", lambda m: info.update(battery=m.volts[3]), qos_profile_sensor_data)
    n.create_subscription(String, "/slam_status", lambda m: info.update(slam=m.data), QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
except ImportError: print("(no battery and tag display: source ~/mbot_ws/install/setup.bash first)")

def send(v, w):
    if pub: t = Twist(); t.linear.x, t.angular.z = float(v), float(w); pub.publish(t)
def shape(x):                                        # 15% dead zone, then finer control near the middle
    x = max(-1., min(1., x / 32767)); s = max(0., abs(x) - .15) / .85; return (s * .5 + s * s * .5) * (1 if x > 0 else -1)

print(f"Gamepad: {name} ({dev}).", "TEST: nothing is sent." if a.test else f"Hold L1/L2/R1/R2 + left stick. Up to {a.speed} m/s, {a.turn} rad/s.")
if pub and n.count_publishers("/cmd_vel") > 1: print("WARNING: another program also sends /cmd_vel. Stop it first.")
print("Link check:", link)
beat = news = time.monotonic(); lost, beats = False, 0
axes, buttons, centred, v, w, idle, shown, dt = {0: 0, 1: 0}, set(), False, 0., 0., 99., 0., .05
try:
    while rclpy.ok():
        t0 = time.monotonic()
        while True:
            try: e = os.read(fd, 8)
            except BlockingIOError: break
            except OSError: e = b""
            if len(e) < 8: raise ConnectionError
            news = t0
            _, val, kind, num = struct.unpack("IhBB", e)
            if kind & 2: axes[num] = val
            elif kind & 1: (buttons.add if val else buttons.discard)(num)
        while sens is not None:
            try: e = os.read(sens, 2400)
            except BlockingIOError: break
            except OSError: raise ConnectionError
            if not e: break
            beat = t0; beats += 1
        quiet = beats < 20 and wireless and t0 - news > 1.5
        lost = (beats >= 20 and t0 - beat > .4) or quiet
        sv, sw = -shape(axes[1]), -shape(axes[0]); hold = bool(buttons & hold_on)
        if not hold: centred = sv == 0 and sw == 0    # some pads report a full stick until first touched: start only from the middle
        go = hold and centred and not lost; tv, tw = (sv * a.speed, sw * a.turn) if go else (0., 0.)
        lim = lambda now, want, r: now + max(-r * dt, min(r * dt, want - now))
        v, w = lim(v, tv, .6 if go else 1.5), lim(w, tw, 5. if go else 12.)
        idle = 0. if go or v or w else idle + dt
        if idle < 1: send(v, w)                       # then silence: the firmware lets go of the wheels and the robot can be pushed
        rclpy.spin_once(n, timeout_sec=0)
        for _ in range(8): rclpy.spin_once(n, timeout_sec=0)
        if t0 - shown > .25:
            shown = t0; B = info["battery"]; moving = ("forward " if v > .01 else "back " if v < -.01 else "") + ("left" if w > .05 else "right" if w < -.05 else "")
            do = "MOVE THE STICK A LITTLE" if quiet and hold and (sv or sw) else "NO LINK TO THE PAD" if lost and not quiet else moving or ("centre the stick first" if hold and not centred else "push the stick" if hold else "HOLD L1 to drive" if sv or sw else "stopped")
            line = f"{do:<16} {v:+.2f} {w:+.1f} | {B:.1f} V{' LOW' if 1 < B < 10 else ''} | tags: {' '.join(f'{k}({c})' for k, c in sorted(tags.items())) or 'none'} | SLAM {info['slam']} | {' '.join(label.get(k, str(k)) for k in sorted(buttons))}"
            print("\r\033[K" + line[:shutil.get_terminal_size().columns - 1], end="", flush=True)
        time.sleep(max(0, dt - (time.monotonic() - t0)))
except ConnectionError: print("\nGamepad disconnected: stopping.")
except KeyboardInterrupt: print("\nStopping.")
finally:
    if rclpy.ok():
        for _ in range(5): send(0, 0); time.sleep(.05)
    print("Tags read:", ", ".join(f"{k} ({c} times)" for k, c in sorted(tags.items())) or "none"); rclpy.try_shutdown()
