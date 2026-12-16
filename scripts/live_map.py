#!/usr/bin/env python3
"""Live map in any browser, nothing to set up:  python3 live_map.py  then open http://<robot>:8080
Only listens (never drives). Start it once and leave it on: it follows every mapping, Level 3 and accuracy run."""
import math, sys, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import cv2, numpy as np, rclpy
from geometry_msgs.msg import PoseArray, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.qos import DurabilityPolicy, QoSProfile

PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 8080
PAGE = b"""<!doctype html><title>MBot live map</title><meta name=viewport content="width=device-width"><style>body{margin:0;background:#cdcdcd;height:100vh;display:flex;align-items:center;justify-content:center}
img{max-width:100vw;max-height:100vh}</style><img id=m><script>const m=document.getElementById('m');const go=()=>{m.src='/map.png?'+Date.now()};m.onload=()=>setTimeout(go,300);m.onerror=()=>setTimeout(go,1000);go()</script>"""
grid = None; clean = 0.0; pose = None; seen = 0.0; trail = []; tags = []; plan = []; lock = threading.Lock(); cache = (0.0, b"")


def on_map(m, is_clean=False):                          # Event 2 also sends a cleaned map: show that one while it comes
    global grid, clean
    if is_clean: clean = time.time()
    elif time.time() - clean < 3: return
    g = np.array(m.data, np.int8).reshape(m.info.height, m.info.width)
    with lock: grid = (g, m.info.resolution, m.info.origin.position.x, m.info.origin.position.y)

def on_pose(m):
    global pose, seen, trail, tags, plan
    p = m.pose.pose; q = p.orientation
    with lock:
        if time.time() - seen > 5: trail, plan = [], []                  # a new run
        pose = (p.position.x, p.position.y, 2 * math.atan2(q.z, q.w)); seen = time.time()
        if not trail or math.hypot(trail[-1][0] - pose[0], trail[-1][1] - pose[1]) > .02: trail.append(pose[:2])

def on_tags(m):
    global tags
    with lock: tags = [(p.position.x, p.position.y) for p in m.poses]

def on_plan(m):
    global plan
    with lock: plan = [(p.pose.position.x, p.pose.position.y) for p in m.poses]


def draw():
    with lock: G, X, live, T, A, P = grid, pose, time.time() - seen < 3, list(trail), list(tags), list(plan)
    known = np.argwhere(G[0] >= 0) if G else []
    if not len(known):
        I = np.full((600, 900, 3), 205, np.uint8); cv2.putText(I, "Waiting for the robot to start mapping...", (90, 300), 0, 1, (60, 60, 60), 2, cv2.LINE_AA); return I
    g, res, ox, oy = G; a = np.maximum(known.min(0) - 8, 0); b = np.minimum(known.max(0) + 9, g.shape); c = g[a[0]:b[0], a[1]:b[1]]
    I = np.full(c.shape, 205, np.uint8); I[c >= 0] = 254; I[(c >= 25) & (c < 50)] = 225; I[c >= 50] = 0
    S = max(2, int(min(1200 / c.shape[1], 850 / c.shape[0]))); I = cv2.cvtColor(cv2.resize(I[::-1], None, fx=S, fy=S, interpolation=cv2.INTER_NEAREST), cv2.COLOR_GRAY2BGR); h = I.shape[0]
    px = lambda p: (int(((p[0] - ox) / res - a[1]) * S), int(h - ((p[1] - oy) / res - a[0]) * S))
    line = lambda L, col, w: len(L) > 1 and cv2.polylines(I, [np.array([px(p) for p in L], np.int32)], False, col, w, cv2.LINE_AA)
    line(T, (230, 160, 60), 2)
    if live: line(P, (60, 180, 60), 2)
    for t in A: cv2.circle(I, px(t), 10, (0, 0, 220), -1, cv2.LINE_AA)
    if X:
        cv2.circle(I, px(X), int(.09 / res * S), (200, 90, 0), -1, cv2.LINE_AA)
        cv2.line(I, px(X), px((X[0] + .13 * math.cos(X[2]), X[1] + .13 * math.sin(X[2]))), (0, 220, 255), 5, cv2.LINE_AA)
    I = cv2.copyMakeBorder(I, 44, 0, 0, max(0, 620 - I.shape[1]), cv2.BORDER_CONSTANT, value=(205, 205, 205))
    cv2.putText(I, ("LIVE" if live else "Stopped") + f"   tags found: {len(A)}", (12, 31), 0, .9, (0, 130, 0) if live else (90, 90, 90), 2, cv2.LINE_AA)
    return I


class Page(BaseHTTPRequestHandler):
    def log_message(self, *a): pass
    def do_GET(self):
        global cache
        body, kind = PAGE, "text/html"
        if self.path.startswith("/map.png"):
            if time.time() - cache[0] > .3: cache = (time.time(), cv2.imencode(".png", draw())[1].tobytes())       # shared by all viewers
            body, kind = cache[1], "image/png"
        try:
            self.send_response(200); self.send_header("Content-Type", kind); self.send_header("Cache-Control", "no-store"); self.send_header("Content-Length", str(len(body))); self.end_headers(); self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError): pass


if __name__ == "__main__":
    rclpy.init(); n = rclpy.create_node("live_map"); keep = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    n.create_subscription(OccupancyGrid, "/map", on_map, keep); n.create_subscription(OccupancyGrid, "/map_clean", lambda m: on_map(m, True), keep); n.create_subscription(PoseArray, "/tag_obstacles", on_tags, keep)
    n.create_subscription(PoseWithCovarianceStamped, "/estimated_pose", on_pose, 10); n.create_subscription(Path, "/planned_path", on_plan, 10)
    srv = ThreadingHTTPServer(("", PORT), Page); srv.daemon_threads = True; threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f"Live map on port {PORT}. Ctrl+C ends it.", flush=True)
    try: rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
