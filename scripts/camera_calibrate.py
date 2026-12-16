#!/usr/bin/env python3
"""Calibrate the robot's camera from a plain terminal, no window needed. Same library and result as the ROS calibrator.

    python3 ~/mbot_ros_labs/src/scripts/camera_calibrate.py --size 6x8 --square 0.025
--size = INNER corners of the board (squares minus one, each way), --square = side of one square in metres.
Starts the camera itself. Hold the board in front of the robot and follow the hints; every new view beeps. To see the picture, open
~/mbot_ros_labs/Competition/calibration/preview.jpg in VS Code. Ctrl+C: calibrate with the views so far (12 or more).
"""
import argparse, os, shutil, signal, subprocess, sys, time
from pathlib import Path
import cv2, numpy as np, rclpy
from camera_calibration.calibrator import ChessboardInfo, MonoCalibrator
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); A = p.add_argument
A("--size", default="6x8"); A("--square", type=float, default=0.025); A("--no-camera", action="store_true", help="/camera/image_raw is already being published")
A("--out", default=str(Path.home() / "mbot_ros_labs/Competition/calibration")); A("--install-to", default=str(Path.home() / "mbot_ws/src/mbot_vision/calibration"))
a = p.parse_args(); cols, rows = map(int, a.size.lower().split("x")); out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
if not .005 <= a.square <= .2: sys.exit("--square is in metres: 25 mm is 0.025")

cam = None
if not a.no_camera:
    cam = subprocess.Popen(["ros2", "run", "camera_ros", "camera_node", "--ros-args", "-p", "orientation:=180", "-p", "width:=640", "-p", "height:=480", "-p", "format:=BGR888"], stdout=open(out / "camera.log", "w"), stderr=subprocess.STDOUT, start_new_session=True)
rclpy.init(); n = Node("camera_calibrate"); box = [None, 0]
def on_image(m): box[0] = m; box[1] += 1
n.create_subscription(Image, "/camera/image_raw", on_image, qos_profile_sensor_data)
c = MonoCalibrator([ChessboardInfo("chessboard", cols, rows, a.square)])
HINT = {"X": ("towards the picture's LEFT edge (your right hand side when you face the robot)", "towards the picture's RIGHT edge (your left hand side when you face the robot)"), "Y": ("higher up", "lower down")}


def hints(P):
    h = []
    for name, lo, hi, done in P:
        if done >= 1: continue
        if name in HINT: h += ([HINT[name][0]] if lo > .15 else []) + ([HINT[name][1]] if hi < .85 else [])
        elif name == "Size": h.append("closer, until it nearly fills the picture")
        else: h.append("tilted about 45 deg (left or right side away from the camera)")
    return h


def error(K, D):       # reprojection error of every view, px
    obj = np.zeros((cols * rows, 3), np.float32); obj[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * a.square; E = []
    for co, _, b in c.good_corners:
        o = np.zeros((b.n_cols * b.n_rows, 3), np.float32); o[:, :2] = np.mgrid[0:b.n_cols, 0:b.n_rows].T.reshape(-1, 2) * b.dim
        _, r, t = cv2.solvePnP(o, co, K, D); q, _ = cv2.projectPoints(o, r, t, K, D); E.append(float(np.sqrt(((q - co) ** 2).sum(-1).mean())))
    return np.array(E)


t0 = time.time(); said = saved = seen = 0.0; P = None; count = 0; early = False
print(f"Board: {cols} x {rows} inner corners, squares of {1e3 * a.square:g} mm. Waiting for the camera...", flush=True)
try:
    while rclpy.ok():
        rclpy.spin_once(n, timeout_sec=.2); now = time.time()
        if box[0] is None:
            if box[1] == 0 and now - t0 > 25: sys.exit(f"No pictures from the camera after 25 s. See {out}/camera.log. Is another program using the camera?")
            continue
        m, box[0] = box[0], None
        if count == 0 and box[1] == 1: print("Camera OK. Hold the board still for a second in each position.", flush=True); seen = now
        d = c.handle_msg(m); k = len(c.db); P = d.params or P
        if c.last_frame_corners is not None: seen = now
        if now - saved > .5: cv2.imwrite(str(out / ".preview.jpg"), d.scrib); os.replace(out / ".preview.jpg", out / "preview.jpg"); saved = now
        if k > count:
            count = k; said = now; h = hints(P); bar = "  ".join(f"{nm} {100 * q:3.0f}%" for nm, _, _, q in P); print(f"\a{k:3d} views | {bar} | next: {h[0] if h else 'a few more, anywhere'}", flush=True)
            if c.goodenough and k >= 15: break
        elif now - seen > 8 and now - said > 8: print(f"    board not found. All {cols} x {rows} inner corners must be in the picture, sharp, without glare. Is --size right?", flush=True); said = now
        elif now - said > 8: h = hints(P) if P else []; print(f"    nothing new. Move the board {h[0] if h else 'somewhere else'}", flush=True); said = now
except KeyboardInterrupt: early = True; print()
finally:
    if cam and cam.poll() is None:
        os.killpg(cam.pid, signal.SIGINT)
        try: cam.wait(5)
        except subprocess.TimeoutExpired: os.killpg(cam.pid, signal.SIGKILL)
if len(c.db) < 12: sys.exit(f"Only {len(c.db)} views, 12 or more are needed. Nothing saved.")
if early and not c.goodenough: print("Stopped early: the distortion near the picture's edges may be less accurate.")
print(f"Calibrating with {len(c.db)} views...", flush=True); c.do_calibration(); K, D = np.array(c.intrinsics, float), np.array(c.distortion, float); E = error(K, D); rms = float(np.sqrt((E ** 2).mean()))
w, h = c.size; fov = 2 * np.degrees(np.arctan(w / 2 / K[0, 0])); (out / "ost.yaml").write_text(c.yaml())
for i, (_, g) in enumerate(c.db): cv2.imwrite(str(out / f"view_{i:02d}.png"), g)
print(f"\nReprojection error {rms:.3f} px (worst view {E.max():.2f}) | focal length {K[0, 0]:.1f} x {K[1, 1]:.1f} px | centre {K[0, 2]:.1f}, {K[1, 2]:.1f} | horizontal view {fov:.1f} deg")
bad = [s for ok, s in ((rms < 1.0, "the error is above 1 px: redo it with the board held still and flat"), (abs(K[0, 0] / K[1, 1] - 1) < .03, "the two focal lengths differ by more than 3%"), (abs(K[0, 2] - w / 2) < 60 and abs(K[1, 2] - h / 2) < 60, "the centre is more than 60 px off the middle")) if not ok]
if bad: sys.exit("NOT installed: " + "; ".join(bad) + f". Result kept in {out}/ost.yaml")
dst = Path(a.install_to) / "ost.yaml"
if dst.exists(): shutil.copy(dst, dst.with_name(f"ost_before_{time.strftime('%Y%m%d_%H%M%S')}.yaml"))
shutil.copy(out / "ost.yaml", dst); print(f"{'GOOD (under 0.5 px)' if rms < .5 else 'USABLE (0.5 to 1 px)'}. Saved to {dst}\nNow run:\n  cd ~/mbot_ws && colcon build --packages-select mbot_vision && source install/setup.bash")
