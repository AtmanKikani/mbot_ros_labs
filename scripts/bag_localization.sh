#!/usr/bin/env bash
# Offline Task 2.2 run: particle filter localization on the maze1 bag, safe with the robot plugged in
# (isolated ROS_DOMAIN_ID, /cmd_vel never played).
# Usage: bag_localization.sh <out_dir> <num_particles>
# Output: <out_dir>/pf_<N>.log (PF_TIMING lines) and <out_dir>/pf_<N>_poses/ (bag of estimated + amcl poses)
set -eo pipefail
OUT_DIR=${1:?out_dir}; N=${2:?num_particles}; BAG=${3:-maze1}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID_OFFLINE:-88}
source /opt/ros/jazzy/setup.bash
source ~/mbot_ros_labs/install/setup.bash
mkdir -p "$OUT_DIR"; LOG="$OUT_DIR/pf_${N}.log"; REC="$OUT_DIR/pf_${N}_poses"
rm -rf "$REC"

setsid ros2 run mbot_slam localization_node --ros-args -p publish_tf:=false -p num_particles:=$N > "$LOG" 2>&1 &
NODE=$!
setsid ros2 bag record /estimated_pose /amcl_pose /odom_path -o "$REC" > "$OUT_DIR/pf_${N}_record.log" 2>&1 &
REC_PID=$!
trap 'kill -INT -- -$REC_PID 2>/dev/null; sleep 2; kill -INT -- -$NODE 2>/dev/null; sleep 1; kill -TERM -- -$NODE -$REC_PID 2>/dev/null || true' EXIT
sleep 4

ros2 bag play ~/mbot_ros_labs/src/mbot_rosbags/$BAG \
  --topics /scan /tf /tf_static /odom /imu /map /initialpose /amcl_pose >> "$LOG" 2>&1
sleep 2
grep PF_TIMING "$LOG" | tail -1 || echo "no PF_TIMING lines (did the filter initialise?)"
