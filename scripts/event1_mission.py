#!/usr/bin/env python3
"""Event 1 runs, started by event1.launch.py (mode, run_dir):
  accuracy  follow the announced path on the SLAM pose while mapping, correct the end pose, save the map and a picture of it
  speed     the announced path in race mode (about 15 s)          race  the planned racing line around the cones (about 10 s)
Prints one SUMMARY line and exits, which ends the run."""
import math, os, subprocess, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from geometry_msgs.msg import Pose2D, PoseWithCovarianceStamped, Twist
from mbot_interfaces.msg import Pose2DArray
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import Trigger

FT = 0.3048
PATH = [(2, 0), (2, 2), (4, 2), (4, 0), (6, 0), (6, 4), (0, 4), (0, 0)]        # ft, as in event1_publisher.cpp
yaw = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Mission(Node):
    def __init__(self):
        super().__init__("event1_mission"); p = lambda n, v: self.declare_parameter(n, v).value
        self.mode, self.dir, self.line = p("mode", "accuracy"), os.path.expanduser(p("run_dir", "~/mbot_ros_labs/Competition/event1_runs/latest")), os.path.expanduser(p("line", ""))
        self.slam = self.mode == "accuracy"; self.pose = None; self.status = ""; self.first = self.last = None
        self.pub = self.create_publisher(Pose2DArray, "/waypoints", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 20)
        self.create_subscription(String, "/controller_status", lambda m: setattr(self, "status", m.data), QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        kind, topic = (PoseWithCovarianceStamped, "/estimated_pose") if self.slam else (Odometry, "/odom")
        self.create_subscription(kind, topic, lambda m: setattr(self, "pose", (m.pose.pose.position.x, m.pose.pose.position.y, yaw(m.pose.pose.orientation), time.time())), 10)

    def on_cmd(self, m):
        if m.linear.x or m.angular.z: self.last = time.time(); self.first = self.first or self.last

    def say(self, s): self.get_logger().info(s)
    def wait(self, ok, most):                                   # keeps receiving; True as soon as ok() is
        t = time.time()
        while time.time() - t < most:
            rclpy.spin_once(self, timeout_sec=0.02)
            if ok(): return True
        return False

    def call(self, srv, most=10.0):
        c = self.create_client(Trigger, srv)
        if not c.wait_for_service(timeout_sec=5.0): return None
        f = c.call_async(Trigger.Request()); self.wait(f.done, most); return f.result() if f.done() else None

    def drive(self, points, most):
        """Send one plan and wait until the robot has stopped. Standing still for 1.5 s ends it, an emergency stop doesn't."""
        m = Pose2DArray(); m.poses = [Pose2D(x=float(x), y=float(y), theta=float(a)) for x, y, a in points]; t = time.time(); self.pub.publish(m)
        self.wait(lambda: self.last and self.last > t, 4.0)
        if not (self.last and self.last > t): return False
        return self.wait(lambda: time.time() - self.last > 1.5 and self.status in ("", "idle"), most)

    def run(self):
        if not self.wait(lambda: self.pose is not None, 30): return False, "no pose: is the robot's board running?"
        if not self.wait(lambda: self.count_subscribers("/waypoints") > 0, 10): return False, "the controller isn't running"
        self.say(f"mode {self.mode}: standing still for 4 s"); self.wait(lambda: False, 4.0)
        if not self.slam:
            r = self.call("/reset_odometry")
            if r is None: return False, "/reset_odometry doesn't answer"
            if not self.wait(lambda: math.hypot(*self.pose[:2]) < 0.005 and abs(self.pose[2]) < 0.01, 3.0): return False, f"odometry wasn't reset: {self.pose[:3]}"
        if self.mode == "race":
            rows = [l.split(",") for l in open(self.line).read().split("\n")[1:] if l.count(",") >= 2]; pts = [tuple(map(float, r[:3])) for r in rows]
        else: pts = [(x * FT, y * FT, 0.0) for x, y in PATH]
        self.say(f"GO: {len(pts)} points")
        if not self.drive(pts, 150 if self.slam else 60): return False, "the robot didn't move" if not self.first else "time limit"
        took = self.last - self.first; fixes = 0
        if self.slam:
            self.wait(lambda: False, 0.8)
            while fixes < 3 and (math.hypot(*self.pose[:2]) > 0.010 or abs(self.pose[2]) > math.radians(2.5)):
                fixes += 1; self.say(f"correcting the end pose: {100 * math.hypot(*self.pose[:2]):.1f} cm, {math.degrees(self.pose[2]):.1f} deg off"); self.drive([(0, 0, 0)], 20); self.wait(lambda: False, 0.8)
        else: self.wait(lambda: False, 0.5)
        x, y, a, _ = self.pose; d = math.degrees(a); lim = (3, 15) if self.slam else (20, 45); ok = max(abs(x), abs(y)) * 100 <= lim[0] and abs(d) <= lim[1]
        text = f"drove {took:.1f} s, end x {100 * x:+.1f} y {100 * y:+.1f} cm {d:+.1f} deg by {'SLAM' if self.slam else 'odometry'}"
        if self.slam:
            r = self.call("/save_map"); saved = bool(r and r.success); ok = ok and saved; text += f", {fixes} corrections, " + ("map saved" if saved else "MAP NOT SAVED")
            if saved: subprocess.run([sys.executable, os.path.join(os.path.dirname(os.path.abspath(__file__)), "map_picture.py"), self.dir], timeout=20)
        elif took > 50: ok = False
        return ok, text


if __name__ == "__main__":
    rclpy.init(); n = Mission()
    try: good, what = n.run()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): good, what = False, "stopped"
    s = f"SUMMARY {n.mode} {'OK' if good else 'INCOMPLETE'}: {what}"; print(f"[event1_mission] {s}", flush=True)
    os.makedirs(n.dir, exist_ok=True); open(os.path.join(n.dir, f"summary_{n.mode}.txt"), "w").write(s + "\n")
