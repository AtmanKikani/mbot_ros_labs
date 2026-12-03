#!/usr/bin/env bash
# Offline odometry mapping from a ROS bag, safe to run with the robot plugged in.
#   - isolated ROS_DOMAIN_ID, so nothing reaches the robot's micro-ROS agent
#   - plays only the topics mapping needs (never /cmd_vel)
# Usage: bag_mapping.sh <out_dir> <map_name> [deskew:=true|false] [bag=slam_test] [node=mapping]
#   node=mapping runs mapping.launch.py; node=slam runs slam_node (Task 2.3)
set -euo pipefail
OUT_DIR=${1:?out_dir}; NAME=${2:?map_name}; DESKEW=${3:-true}; BAG=${4:-slam_test}; NODE=${5:-mapping}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID_OFFLINE:-88}
set +u  # ROS setup scripts reference unset variables
source /opt/ros/jazzy/setup.bash
source ~/mbot_ros_labs/install/setup.bash
set -u
mkdir -p "$OUT_DIR"
LOG="$OUT_DIR/${NAME}.log"

if [ "$NODE" = slam ]; then
  setsid ros2 run mbot_slam slam_node > "$LOG" 2>&1 &
else
  # same as mapping.launch.py (identity map->odom + mapping_node), but with the deskew param
  setsid bash -c "ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id odom &
                  exec ros2 run mbot_slam mapping_node --ros-args -p deskew:=$DESKEW" > "$LOG" 2>&1 &
fi
PID=$!
trap 'kill -- -$PID 2>/dev/null || true' EXIT
sleep 3

# BAG: a name under mbot_rosbags/ (slam_test, maze1) or a path to any bag directory (e.g. a live_run bag)
[ -d "$BAG" ] && BAG_PATH="$BAG" || BAG_PATH=~/mbot_ros_labs/src/mbot_rosbags/$BAG
ros2 bag play "$BAG_PATH" --rate "${RATE:-1}" --topics /scan /tf /tf_static /odom /imu >> "$LOG" 2>&1
sleep 3
(cd "$OUT_DIR" && ros2 run nav2_map_server map_saver_cli -f "$NAME" >> "$LOG" 2>&1)
echo "saved $OUT_DIR/$NAME.pgm"
