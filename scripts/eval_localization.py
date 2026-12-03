#!/usr/bin/env python3
"""Task 2.2 evaluation: estimated pose vs nav2 AMCL reference, from pose bags made by bag_localization.sh.
Usage: eval_localization.py <out.png> <map_bag_dir> <pf_N_poses> [pf_M_poses ...]
For every /amcl_pose, the estimate is linearly interpolated at the same stamp (heading via unwrap).
"""
import sys, os, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Path
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt

def read(bag, topics):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    r.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    out = {t: [] for t in topics}
    while r.has_next():
        t, d, _ = r.read_next(); out[t].append(deserialize_message(d, topics[t]))
    return out

yaw = lambda q: np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
def poses(msgs):
    a = np.array([(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y,
                   yaw(m.pose.pose.orientation)) for m in msgs])
    return a[np.argsort(a[:, 0])]

out_png, map_bag, runs = sys.argv[1], sys.argv[2], sys.argv[3:]
grid = read(map_bag, {"/map": OccupancyGrid})["/map"][0]
g = np.array(grid.data).reshape(grid.info.height, grid.info.width); res = grid.info.resolution
ox, oy = grid.info.origin.position.x, grid.info.origin.position.y
img = np.where(g < 0, 205, np.where(g > 50, 0, 254))

fig, axs = plt.subplots(1, len(runs), figsize=(6.5 * len(runs), 6.5), squeeze=False)
for ax, run in zip(axs[0], runs):
    d = read(run, {"/estimated_pose": PoseWithCovarianceStamped, "/amcl_pose": PoseWithCovarianceStamped, "/odom_path": Path})
    est, ref = poses(d["/estimated_pose"]), poses(d["/amcl_pose"])
    ref = ref[(ref[:, 0] >= est[0, 0]) & (ref[:, 0] <= est[-1, 0])]
    ex = np.interp(ref[:, 0], est[:, 0], est[:, 1]); ey = np.interp(ref[:, 0], est[:, 0], est[:, 2])
    eth = np.interp(ref[:, 0], est[:, 0], np.unwrap(est[:, 3]))
    dpos = np.hypot(ex - ref[:, 1], ey - ref[:, 2]) * 100
    dth = np.degrees(np.abs(np.angle(np.exp(1j * (eth - ref[:, 3])))))
    name = os.path.basename(run.rstrip("/")).replace("_poses", "")
    print(f"{name:10s} vs AMCL ({len(ref)} poses): position RMSE {np.sqrt(np.mean(dpos**2)):5.2f} cm, "
          f"max {dpos.max():5.2f} cm | heading RMSE {np.sqrt(np.mean(dth**2)):4.2f} deg, max {dth.max():4.2f} deg")
    ax.imshow(img, cmap="gray", origin="lower", vmin=0, vmax=255,
              extent=[ox, ox + g.shape[1] * res, oy, oy + g.shape[0] * res])
    if d["/odom_path"]:
        # odom path is in the odom frame; express it in map by aligning its first pose with the
        # filter's first estimate (the initial pose), i.e. "dead reckoning from the same start"
        op = d["/odom_path"][-1].poses
        o = np.array([(p.pose.position.x, p.pose.position.y, yaw(p.pose.orientation)) for p in op])
        rot = est[0, 3] - o[0, 2]; c, s_ = np.cos(rot), np.sin(rot)
        rx, ry = o[:, 0] - o[0, 0], o[:, 1] - o[0, 1]
        ax.plot(est[0, 1] + c * rx - s_ * ry, est[0, 2] + s_ * rx + c * ry, "tab:gray", lw=1, ls="--", label="odometry (dead reckoning)")
    ax.plot(ref[:, 1], ref[:, 2], "tab:red", lw=2.5, alpha=.6, label="reference (nav2 AMCL)")
    ax.plot(est[:, 1], est[:, 2], "tab:blue", lw=1.2, label="our particle filter")
    allx = np.r_[ref[:, 1], est[:, 1]]; ally = np.r_[ref[:, 2], est[:, 2]]
    ax.set_xlim(allx.min() - .6, allx.max() + .6); ax.set_ylim(ally.min() - .6, ally.max() + .6); ax.set_aspect("equal")
    ax.set_title(f"{name}: position RMSE {np.sqrt(np.mean(dpos**2)):.1f} cm, heading RMSE {np.sqrt(np.mean(dth**2)):.1f}°")
    ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]"); ax.legend(loc="best", fontsize=8)
fig.tight_layout(); fig.savefig(out_png, dpi=130); print("wrote", out_png)
