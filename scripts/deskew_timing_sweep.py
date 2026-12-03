#!/usr/bin/env python3
"""Find the lidar ray-timing convention empirically from a bag.
Replays odometry mapping in numpy (same maths as mapping_node) under different assumptions of
when ray i was measured, and scores each map by how *sharp* it is: the fraction of all hit
endpoints that land in the 'wall' cells (cells with >= 3 hits). A correct timing model piles
repeated hits of the same wall into the same cells; a wrong one smears them.
Usage: deskew_timing_sweep.py <bag_dir>
"""
import sys, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

bag = sys.argv[1]
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
r.set_filter(rosbag2_py.StorageFilter(topics=["/scan", "/tf", "/tf_static"]))
scans, odom, static = [], [], {}
yaw = lambda q: np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
st = lambda s: s.sec + s.nanosec * 1e-9
while r.has_next():
    topic, data, _ = r.read_next()
    if topic == "/scan":
        m = deserialize_message(data, LaserScan)
        scans.append((st(m.header.stamp), m.scan_time, m.angle_min, m.angle_increment, np.array(m.ranges), m.range_min, m.range_max))
    else:
        for t in deserialize_message(data, TFMessage).transforms:
            if topic == "/tf_static":
                static[t.child_frame_id] = (t.header.frame_id, t.transform.translation.x, t.transform.translation.y, yaw(t.transform.rotation))
            elif t.child_frame_id == "base_footprint":
                odom.append((st(t.header.stamp), t.transform.translation.x, t.transform.translation.y, yaw(t.transform.rotation)))
odom = np.array(sorted(odom)); ot, ox, oy, oth = odom.T; oth_u = np.unwrap(oth)
# compose the static chain base_footprint -> ... -> lidar_link (planar)
lx, ly, lth, f = 0.0, 0.0, 0.0, "lidar_link"
chain = []
while f in static and f != "base_footprint":
    p, x, y, th = static[f]; chain.append((x, y, th)); f = p
for x, y, th in reversed(chain):
    lx, ly = lx + np.cos(lth) * x - np.sin(lth) * y, ly + np.sin(lth) * x + np.cos(lth) * y; lth += th
periods = np.diff([s[0] for s in scans])
print(f"{len(scans)} scans, odom tf {len(ot)} msgs ({len(ot)/(ot[-1]-ot[0]):.0f} Hz); lidar in base: x={lx:.3f} y={ly:.3f} yaw={lth:.4f}")
print(f"scan_time median {np.median([s[1] for s in scans])*1e3:.1f} ms; stamp-to-stamp period median {np.median(periods)*1e3:.1f} ms")

def lidar_pose(t):
    x, y, th = np.interp(t, ot, ox), np.interp(t, ot, oy), np.interp(t, ot, oth_u)
    return x + np.cos(th) * lx - np.sin(th) * ly, y + np.sin(th) * lx + np.cos(th) * ly, th + lth

RES = 0.05
import yaml, os
from PIL import Image
from scipy.ndimage import distance_transform_edt
ref_yaml = os.path.join(os.path.dirname(os.path.abspath(bag)), os.path.basename(os.path.abspath(bag)) + ".yaml")
rm = yaml.safe_load(open(ref_yaml)); rimg = np.flipud(np.array(Image.open(os.path.join(os.path.dirname(ref_yaml), rm["image"]))))
rdist = distance_transform_edt(~(rimg < 50)) * rm["resolution"]; rres = rm["resolution"]; rox, roy = rm["origin"][:2]

def score(time_of_ray):
    """time_of_ray(stamp, scan_time, period, i, N) -> measurement time per ray.
    Returns (mean distance of hits to nearest reference wall [cm], cells holding 90% of hits)."""
    pts = []
    for k, (stamp, stime, amin, ainc, rng, rmin, rmax) in enumerate(scans):
        N = len(rng); i = np.arange(N); ok = np.isfinite(rng) & (rng >= rmin) & (rng <= rmax)
        period = periods[min(k, len(periods) - 1)]
        tt = time_of_ray(stamp, stime, period, i[ok], N)
        if tt.min() < ot[0] or tt.max() > ot[-1]: continue
        x, y, th = lidar_pose(tt); a = th + amin + i[ok] * ainc
        pts.append(np.c_[x + rng[ok] * np.cos(a), y + rng[ok] * np.sin(a)])
    P = np.vstack(pts)
    c = ((P[:, 0] - rox) / rres).astype(int); r = ((P[:, 1] - roy) / rres).astype(int)
    ok = (r >= 0) & (r < rdist.shape[0]) & (c >= 0) & (c < rdist.shape[1])
    d = np.full(len(P), 0.2); d[ok] = np.minimum(rdist[r[ok], c[ok]], 0.2)
    _, cnt = np.unique(np.floor(P / RES).astype(int), axis=0, return_counts=True)
    cnt = np.sort(cnt)[::-1]; k90 = np.searchsorted(np.cumsum(cnt), 0.9 * cnt.sum()) + 1
    return d.mean() * 100, k90

print(f"{'model':38s} {'mean dist to ref wall':>22s} {'cells for 90% of hits':>22s}")
d0, k0 = score(lambda s, d, p, i, N: np.full(i.shape, s))
print(f"{'no deskew (all rays at stamp)':38s} {d0:19.2f} cm {k0:22d}")
best = (d0, "no deskew")
for name, rev in [("forward", False), ("REVERSED", True)]:
    for off in range(-100, 41, 20):
        f = (lambda s, d, p, i, N, o=off/1e3, rv=rev: s + o + d * ((N - 1 - i) if rv else i) / (N - 1))
        dm, k = score(f); tag = f"{name} order, offset {off:+4d} ms"
        print(f"{tag:38s} {dm:19.2f} cm {k:22d}"); best = min(best, (dm, tag))
print("BEST:", best[1], f"({best[0]:.2f} cm)")
