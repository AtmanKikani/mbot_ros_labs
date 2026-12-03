#!/usr/bin/env bash
# One-command live mapping / SLAM run with bag recording and ground-truth logging.
#
#   live_run.sh <run_name> [mapping|slam] [deskew:=true|false]
#
# Starts: mbot_bringup (lidar + TF) -> resets odometry -> mapping (or slam_node) -> bag record.
# You drive separately (teleop or the CP1 controller) in another terminal.
# Press ENTER when the robot is back on its start mark: the script prints the odometry pose,
# asks for your tape-measured offset, saves the map, then shuts everything down cleanly.
# Everything goes to ~/mbot_ros_labs/Checkpoint 2/live/<run_name>/
set -eo pipefail
RUN=${1:?usage: live_run.sh <run_name> [mapping|slam] [deskew]}; MODE=${2:-mapping}; DESKEW=${3:-true}
OUT="$HOME/mbot_ros_labs/Checkpoint 2/live/$RUN"
[ -e "$OUT" ] && { echo "ERROR: $OUT already exists; pick a new run name (earlier runs are never overwritten)"; exit 1; }
mkdir -p "$OUT"
source /opt/ros/jazzy/setup.bash
source ~/mbot_ros_labs/install/setup.bash

PGIDS=()
start() {  # start <logname> <command...> in its own process group
  local log="$OUT/$1.log"; shift
  setsid "$@" > "$log" 2>&1 & PGIDS+=($!)
}
cleanup() {
  echo "Stopping (bag first, so it is closed cleanly)..."
  for (( k=${#PGIDS[@]}-1; k>=0; k-- )); do kill -INT -- -"${PGIDS[k]}" 2>/dev/null || true; sleep 2; done
  sleep 1
  for p in "${PGIDS[@]}"; do kill -TERM -- -"$p" 2>/dev/null || true; done
  echo "Done. Files in: $OUT"; ls "$OUT"
}
trap cleanup EXIT

echo "[1/4] mbot_bringup (lidar, robot model, TF)"
start bringup ros2 launch mbot_bringup mbot_bringup.launch.py
# One long wait: a single `ros2 topic echo` takes ~4 s on the Pi (CLI startup + discovery), so short
# per-try timeouts never succeed. Returns as soon as the first scan arrives.
if ! timeout 45 ros2 topic echo --once /scan --field header >/dev/null 2>&1; then
  echo "ERROR: no /scan after 45 s, see $OUT/bringup.log"
  grep -q "OPERATION_TIMEOUT" "$OUT/bringup.log" && echo "  -> lidar not responding: unplug/replug the lidar USB, then rerun with a new name"
  exit 1
fi
echo "      /scan OK"

# Foxglove bridge for viewing from the laptop (forward port 8765 over SSH; ws://localhost:8765)
start foxglove ros2 launch foxglove_bridge foxglove_bridge_launch.xml

echo "[2/4] reset odometry"
ros2 service call /reset_odometry std_srvs/srv/Trigger > "$OUT/reset_odometry.log" 2>&1

echo "[3/4] $MODE node"
if [ "$MODE" = slam ]; then
  start slam ros2 run mbot_slam slam_node
else
  start map_odom_tf ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id odom
  start mapping ros2 run mbot_slam mapping_node --ros-args -p deskew:=$DESKEW
fi
sleep 3

echo "[4/4] recording bag"
TOPICS=(/scan /odom /tf /tf_static /imu /cmd_vel)
# slam mode: also log SLAM's own outputs, so the bag is the full "log of the run" for the submission
[ "$MODE" = slam ] && TOPICS+=(/map /estimated_pose /estimated_path /odom_path)
start bag ros2 bag record "${TOPICS[@]}" -o "$OUT/bag"
sleep 2

cat <<EOF

=====================================================================
 RUNNING ($MODE). Watch it from your laptop in Foxglove: forward port 8765 over SSH,
   connect to ws://localhost:8765, 3D panel, frame "map", topics /map /estimated_path /odom_path /scan.
 Or in RViz on NoMachine:
   cd ~/mbot_ros_labs/src/mbot_slam/rviz && ros2 run rviz2 rviz2 -d $([ "$MODE" = slam ] && echo slam || echo mapping).rviz
 Drive in another terminal, e.g.:
   ros2 run teleop_twist_keyboard teleop_twist_keyboard
   (press z ~11 times first: 0.5 m/s -> ~0.16 m/s)
 Drive slowly, turn smoothly, and finish on the START MARK.
 >>> Press ENTER when the robot is stopped on the start mark. <<<
=====================================================================
EOF
read -r

python3 - "$OUT/odom_at_end.txt" <<'PY'
import sys, math, rclpy
from rclpy.wait_for_message import wait_for_message
from nav_msgs.msg import Odometry
rclpy.init(); n = rclpy.create_node("odom_snapshot")
ok, m = wait_for_message(Odometry, n, "/odom", time_to_wait=5.0)
if ok:
    p, q = m.pose.pose.position, m.pose.pose.orientation
    yaw = math.degrees(math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y**2 + q.z**2)))
    s = f"odom at end: x={p.x*100:.1f} cm  y={p.y*100:.1f} cm  yaw={yaw:.1f} deg"
else:
    s = "odom at end: no /odom received"
print(s); open(sys.argv[1], "w").write(s + "\n")
PY

echo "RECORD GROUND TRUTH NOW: the robot's real offset from the start mark (true start = 0,0,0)."
read -r -p "  real dx [cm, +forward along start heading]: " DX
read -r -p "  real dy [cm, +left]: " DY
read -r -p "  real dyaw [deg, +CCW]: " DYAW
echo "ground truth at end: dx=${DX} cm  dy=${DY} cm  dyaw=${DYAW} deg" | tee -a "$OUT/odom_at_end.txt"

echo "Saving map..."
(cd "$OUT" && ros2 run nav2_map_server map_saver_cli -f "${RUN}_map" > map_saver.log 2>&1) \
  && echo "map saved: $OUT/${RUN}_map.pgm" || echo "WARNING: map save failed, see map_saver.log (the bag can regenerate it)"
if [ "$MODE" = slam ]; then
  echo "SCREENSHOT for the submission (Part 1): hide /scan and /particle_cloud (Foxglove) or untick"
  echo "LaserScan and PointCloud2 (RViz); keep the map + /estimated_path + /odom_path visible, then screenshot."
fi
echo "Take your RViz screenshot now if you haven't, then press ENTER to shut down."
read -r
