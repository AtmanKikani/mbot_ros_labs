#!/usr/bin/env bash
# Robot test 1 for Event 2: one hand-driven lap past the tags. The robot only moves while you hold a shoulder button on the gamepad.
#   event2_record.sh <run_name>
# Starts lidar + TF, camera + tag detector and our new SLAM, records everything (camera as compressed pictures), and checks the result.
# Starts gamepad_drive.py by itself; it ends only when you type done. Files: ~/mbot_ros_labs/Competition/event2_runs/<run_name>/
set -eo pipefail
RUN=${1:?usage: event2_record.sh <run_name>}; OUT="$HOME/mbot_ros_labs/Competition/event2_runs/$RUN"
[ -e "$OUT" ] && { echo "ERROR: $OUT already exists; pick a new name"; exit 1; }
[ "$(df --output=avail -m "$HOME" | tail -1)" -gt 2000 ] || { echo "ERROR: less than 2 GB free on the Pi"; exit 1; }
mkdir -p "$OUT"; source /opt/ros/jazzy/setup.bash; source ~/mbot_ws/install/setup.bash; source ~/mbot_ros_labs/install/setup.bash
[ -f ~/mbot_ws/install/mbot_vision/share/mbot_vision/calibration/ost.yaml ] || echo "WARNING: camera not calibrated (no ost.yaml installed): tag distances will be wrong or missing"
PG=(); start() { local log="$OUT/$1.log"; shift; setsid "$@" > "$log" 2>&1 & PG+=($!); disown $!; }
cleanup() { set +e; trap '' HUP PIPE INT; trap - EXIT TERM; echo "Stopping..."; [ -n "${TAG:-}" ] && kill -KILL -- -"$TAG" 2>/dev/null; for ((k=${#PG[@]}-1; k>=0; k--)); do kill -INT -- -"${PG[k]}" 2>/dev/null || true; sleep 1.5; done; sleep 1; for p in "${PG[@]}"; do kill -TERM -- -"$p" 2>/dev/null || true; done; sleep 2; for p in "${PG[@]}"; do kill -KILL -- -"$p" 2>/dev/null || true; done; echo "Files: $OUT"; }
trap cleanup EXIT
trap "exit 1" HUP TERM     # HUP: the terminal was closed or SSH dropped. Without it the robot would drive on
start bringup ros2 launch mbot_bringup mbot_bringup.launch.py
timeout 45 ros2 topic echo --once /scan sensor_msgs/msg/LaserScan --field header >/dev/null 2>&1 || { echo "ERROR: no /scan, see $OUT/bringup.log. If it says OPERATION_TIMEOUT: replug the lidar USB"; exit 1; }
V="$HOME/mbot_ws/install/mbot_vision/share/mbot_vision"; T="$(ros2 pkg prefix --share mbot_nav)/config/tags_event2.yaml"
start camera ros2 run camera_ros camera_node --ros-args -r __node:=camera --params-file "$V/config/camera.yaml" -p jpeg_quality:=80
start rectify ros2 run image_proc rectify_node --ros-args -r image:=/camera/image_raw -r camera_info:=/camera/camera_info
start apriltag env LD_PRELOAD="$(ros2 pkg prefix mbot_nav)/lib/mbot_nav/libfewer_bits.so" "$(ros2 pkg prefix apriltag_ros)/lib/apriltag_ros/apriltag_node" --ros-args -r image_rect:=/image_rect -r camera_info:=/camera/camera_info --params-file "$T"
TAG=${PG[-1]}      # crashes when asked to stop, and the crash report then blocks the Pi for over a minute: kill it outright
start bag ros2 bag record /scan /odom /tf /tf_static /imu /cmd_vel /battery_adc /encoders /motor_vel /detections /camera/camera_info /camera/image_raw/compressed /estimated_pose /slam_status -o "$OUT/bag"
sleep 2; start slam ros2 run mbot_slam slam_node --ros-args -p run_dir:="$OUT"
start foxglove ros2 launch foxglove_bridge foxglove_bridge_launch.xml
timeout 20 ros2 topic echo --once /detections apriltag_msgs/msg/AprilTagDetectionArray --field header >/dev/null 2>&1 && echo "camera and tag detector OK" || echo "WARNING: no /detections, see $OUT/camera.log and apriltag.log. SLAM is still recorded"
for i in $(seq 10); do grep -q "Status: mapping" "$OUT/slam.log" && break; sleep 1; done
grep -q "Status: mapping" "$OUT/slam.log" && echo "SLAM OK" || echo "WARNING: SLAM has not started, see $OUT/slam.log"
V4=$(timeout 8 ros2 topic echo --once /battery_adc mbot_interfaces/msg/BatteryADC --field volts 2>/dev/null | head -1 | tr -d '[]' | awk '{print $4}' || true)
awk -v v="${V4:-0}" 'BEGIN { printf "Battery %.1f V%s\n", v, (v > 1 && v < 10) ? "  <<< LOW: it may die during the lap. A charged one reads about 11 V" : "" }'
cat <<MSG
=====================================================================
 Everything is recording. Don't touch the robot for 10 s...
MSG
sleep 10
cat <<MSG
 DRIVE NOW: hold L1 + left stick, in this same window (no second terminal needed).
 - Every corridor. At each tag: stop about 30 cm in front for 3 s, then turn a full circle.
 - Back at the start: press Ctrl+C, push the robot by hand exactly onto the mark, let go, wait 10 s, then type done.
=====================================================================
MSG
trap : INT                                   # Ctrl+C ends only the driving
while true; do
    python3 ~/mbot_ros_labs/src/scripts/gamepad_drive.py ${GAMEPAD_ARGS:-} || true
    while read -r -t 0.1 _; do :; done       # forget keys pressed while driving
    X=""; read -r -p "STILL RECORDING. Type done + Enter to save and finish, or only Enter to drive again: " X || true
    [ "$X" = done ] && break
done
trap - INT
timeout 20 ros2 service call /save_map std_srvs/srv/Trigger | grep -o "success=.*" || echo "WARNING: the map was not saved"; timeout 10 ros2 topic echo --once /estimated_pose geometry_msgs/msg/PoseWithCovarianceStamped --field pose.pose > "$OUT/end_pose.txt" 2>/dev/null || true
echo "SLAM's end pose, relative to the start:"; cat "$OUT/end_pose.txt"
echo "It should be close to 0 if the robot stands exactly on the start mark. Recording: $(du -sh "$OUT/bag" | cut -f1)"
