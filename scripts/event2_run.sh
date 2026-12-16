#!/usr/bin/env bash
# Event 1 and 2 on the robot. THE ROBOT DRIVES BY ITSELF. Any gamepad button stops it, and so does Ctrl+C.
#   event2_run.sh map <name> [parameters...]      Level 1: explore, find the tags, return, save
#   event2_run.sh patrol <name> [parameters...]   Level 3: put the robot anywhere in the mapped maze first
#   event2_run.sh accuracy|speed|race <name>      Event 1: with SLAM | announced path, fast | racing line. See event1_mission.py
# Extra launch arguments, e.g. expected_tags:=3. Files: ~/mbot_ros_labs/Competition/event1_runs or event2_runs/<name>/
set -eo pipefail
MODE=${1:?usage: event2_run.sh map|patrol <name>}; RUN=${2:?usage: event2_run.sh map|patrol <name>}; shift 2
case "$MODE" in map|patrol) E=event2;; accuracy|speed|race) E=event1;; *) echo "first argument: map, patrol, accuracy, speed or race"; exit 1;; esac
D="$HOME/mbot_ros_labs/Competition/${E}_runs/$RUN"; L="$D/${MODE}_$(date +%H%M%S)"
{ [ "$MODE" = map ] || [ "$MODE" = accuracy ]; } && [ -e "$D/points.bin" ] && { echo "ERROR: $D already has a map; pick a new name"; exit 1; }
[ "$MODE" = patrol ] && [ ! -e "$D/points.bin" ] && { echo "ERROR: no saved map in $D"; exit 1; }
mkdir -p "$L"; source /opt/ros/jazzy/setup.bash; source ~/mbot_ws/install/setup.bash; source ~/mbot_ros_labs/install/setup.bash
[ $E = event1 ] || [ -f ~/mbot_ws/install/mbot_vision/share/mbot_vision/calibration/ost.yaml ] || echo "WARNING: the camera is not calibrated: tags will be misplaced"
PG=(); start() { local log="$L/$1.log"; shift; setsid "$@" > "$log" 2>&1 & PG+=($!); disown $!; }
halt() { timeout 3 ros2 topic pub --times 3 -r 10 /cmd_vel geometry_msgs/msg/Twist '{}' >/dev/null 2>&1 || true; }
# The driving nodes go first: the firmware stops the wheels when no command arrives
cleanup() { set +e; trap '' HUP PIPE INT; trap - EXIT TERM; [ -n "${PG[2]:-}" ] && pkill -KILL -g "${PG[-1]}" -f controller_node; [ -n "${PAD:-}" ] && kill -KILL $PAD 2>/dev/null; echo; echo "Stopping..."; for ((k=${#PG[@]}-1; k>=0; k--)); do kill -INT -- -"${PG[k]}" 2>/dev/null || true; [ $k = $((${#PG[@]}-1)) ] && halt; sleep 1; done; sleep 2; for p in "${PG[@]}"; do kill -TERM -- -"$p" 2>/dev/null || true; done; sleep 2; for p in "${PG[@]}"; do kill -KILL -- -"$p" 2>/dev/null || true; done; echo "Logs and bag: $L"; }
trap cleanup EXIT
trap "exit 1" HUP TERM INT     # HUP: the terminal was closed or SSH dropped. Without it the robot would drive on
start bringup ros2 launch mbot_bringup mbot_bringup.launch.py
timeout 45 ros2 topic echo --once /scan sensor_msgs/msg/LaserScan --field header >/dev/null 2>&1 || { echo "ERROR: no /scan, see $L/bringup.log. If it says OPERATION_TIMEOUT: replug the lidar USB"; exit 1; }
start bag ros2 bag record /scan /odom /tf /tf_static /imu /cmd_vel /battery_adc /detections /camera/camera_info /estimated_pose /slam_status /nav_status /controller_status /waypoints /goal_pose /goal_point /tag_obstacles -o "$L/bag"
[ "$MODE" = speed ] || [ "$MODE" = race ] || start foxglove ros2 launch foxglove_bridge foxglove_bridge_launch.xml
sleep 2
V4=$(timeout 8 ros2 topic echo --once /battery_adc mbot_interfaces/msg/BatteryADC --field volts 2>/dev/null | head -1 | tr -d '[]' | awk '{print $4}' || true)
awk -v v="${V4:-0}" 'BEGIN { printf "Battery %.1f V%s\n", v, (v > 1 && v < 10.3) ? "  <<< LOW: use a charged one (about 11 V)" : "" }'
S="$HOME/mbot_ros_labs/src/scripts/pad_stop.py"
if python3 "$S" check; then echo "STOP: press ANY button on the gamepad, or Ctrl+C here."; else echo "WARNING: no gamepad connected. Only Ctrl+C stops the robot."; fi
echo "The robot will DRIVE BY ITSELF ($MODE). Hands off."
while read -r -t 0.1 _; do :; done           # forget keys pressed too early
X=""; while [ "$X" != go ]; do read -r -p ">>> Type go + Enter to start, Ctrl+C to leave: " X; done
T0=$(date +%s); start $E ros2 launch ${EVENT2_LAUNCH:-mbot_nav $E.launch.py} mode:="$MODE" run_dir:="$D" "$@"
python3 "$S" "${PG[-1]}" ${PAD_ARGS:-} & PAD=$!
tail -n +1 -F --pid="${PG[-1]}" "$L/$E.log" 2>/dev/null | grep --line-buffered -E "event[12]_mission|Raceline|End pose|EMERGENCY|Status:|ERROR|FATAL|died" | sed -u -E 's/\[[0-9.]+\] //' & TP=$!
while kill -0 "${PG[-1]}" 2>/dev/null; do
    if [ -n "$PAD" ] && ! kill -0 $PAD 2>/dev/null; then wait $PAD && break; PAD=""; fi      # 0: a button was pressed
    sleep .2
done
[ -n "$PAD" ] && { kill -KILL $PAD; wait $PAD; } 2>/dev/null
kill $TP 2>/dev/null || true; echo "Finished after $(( $(date +%s) - T0 )) s"
