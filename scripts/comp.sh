#!/usr/bin/env bash
# Competition day, one command per step. Instructions: ~/COMPETITION.md
#   comp.sh check      battery, gamepad, sensors, disk: run it first, and after every battery swap
#   comp.sh calib      Event 1, once on the fresh battery: 1 min, spins on the spot
#   comp.sh accuracy   Event 1 accuracy run with SLAM: 1 min, saves the map
#   comp.sh speed      Event 1 speed run on the announced path: about 15 s
#   comp.sh race       Event 1 speed run on the racing line: about 10 s
#   comp.sh event2     Event 2: mapping, then Level 3. A gamepad button starts each part
#   comp.sh level3     Event 2: only Level 3 again, on the newest map
#   comp.sh map        picture of the newest map
#   comp.sh stop       stops everything
# Every run starts with ONE press of any gamepad button. Once the robot has moved for 1 s, any button stops it.
S="$HOME/mbot_ros_labs/src/scripts"; C="$HOME/mbot_ros_labs/Competition"; PADMAC=98:B6:2F:AE:C1:38; T=$(date +%H%M%S)
newest() { ls -td $1 2>/dev/null | head -1 | xargs -r dirname; }
nodes() { pgrep -f "lib/(mbot_nav|mbot_slam|camera_ros|apriltag_ros|image_proc|sllidar_ros2)/|event[12]_run.sh|event2_full.sh|pad_go.py|pad_stop.py|robot_characterise.py|ros2 bag record" ; }
free() { if [ -n "$(nodes)" ]; then echo "Something is still running. Stop it first:  comp.sh stop"; exit 1; fi; }
ros() { source /opt/ros/jazzy/setup.bash; source ~/mbot_ws/install/setup.bash; source ~/mbot_ros_labs/install/setup.bash; unset ROS_DOMAIN_ID; }
run() { D="$C/$3/$2"; mkdir -p "$D"; { python3 "$S/pad_go.py" | "$S/event2_run.sh" "$1" "$2"; } 2>&1 | tee -a "$D/live.log"; }
picture() { [ -n "$1" ] && python3 "$S/map_picture.py" "$1"; }
case "${1:-}" in
check)
    ros; bad=0; ok() { echo "  ok    $1"; }; no() { echo "  FIX   $1"; bad=1; }
    [ -z "$(nodes)" ] && ok "nothing else is running" || no "old programs are running: comp.sh stop"
    V=$(timeout 8 ros2 topic echo --once /battery_adc mbot_interfaces/msg/BatteryADC --field volts 2>/dev/null | head -1 | tr -d '[]' | awk '{print $4}')
    if [ -z "$V" ]; then no "no data from the robot's board: press its reset button, wait 10 s, check again"
    elif awk -v v="$V" 'BEGIN{exit !(v>=10.3)}'; then ok "battery $(printf %.1f "$V") V"; else no "battery $(printf %.1f "$V") V: use a full one (about 11 V). Below 9.5 V start nothing"; fi
    timeout 8 ros2 topic echo --once /odom nav_msgs/msg/Odometry --field header >/dev/null 2>&1 && ok "odometry" || no "no /odom: press the board's reset button"
    if ls /dev/input/js0 >/dev/null 2>&1; then ok "gamepad connected"; echo "        faster stop if it loses contact (2 s instead of 20), once per connection:  sudo hcitool lst $PADMAC 3200"; else no "gamepad is off: switch it on, wait for a steady light"; fi
    ls /dev/ttyUSB* >/dev/null 2>&1 && ok "lidar plugged in" || no "no lidar on USB: replug it"
    grep -qs ov5647 /sys/class/video4linux/v4l-subdev*/name && ok "camera" || no "camera not found: check the ribbon cable with the robot off, then restart"
    [ -f ~/mbot_ws/install/mbot_vision/share/mbot_vision/calibration/ost.yaml ] && ok "camera calibration" || no "camera calibration is missing"
    F=$(df --output=avail -m / | tail -1); [ "$F" -gt 1500 ] && ok "disk: $F MB free" || no "disk nearly full: $F MB"
    N=""; for p in mbot_nav mbot_slam; do I=~/mbot_ros_labs/install/$p; B=$(ls -t $I/lib/$p/* | head -1); N=$N$(find ~/mbot_ros_labs/src/$p \( -name '*.cpp' -o -name '*.hpp' \) -newer "$B" | head -1); done
    for f in ~/mbot_ros_labs/src/mbot_nav/launch/event*.py; do cmp -s "$f" ~/mbot_ros_labs/install/mbot_nav/share/mbot_nav/launch/"$(basename "$f")" || N="$N $f"; done
    [ -z "$N" ] && ok "the code is built" || no "code changed after the last build: cd ~/mbot_ros_labs && colcon build --packages-select mbot_slam mbot_nav"
    [ $bad = 0 ] && echo "READY" || { echo "NOT READY: see FIX above"; exit 1; } ;;
calib)
    free; ros; echo "The robot will SPIN FAST on the spot, both ways, for about 25 s. Clear 1 m around it, forklift as in the run."
    python3 "$S/pad_go.py" | head -1 >/dev/null
    setsid python3 -u ~/mbot_firmware_ros/tools/characterisation/robot_characterise.py --only still,topspeed --straight 0 > "$C/calib_$T.log" 2>&1 & P=$!
    trap 'pkill -KILL -g $P; exit 1' INT TERM HUP
    echo "It stands still for 15 s, then spins. Any button stops it."; ( sleep 4; exec python3 "$S/pad_stop.py" $P --calib ) & Q=$!
    tail -n +1 -f --pid=$P "$C/calib_$T.log"; pkill -KILL -P $Q 2>/dev/null; kill -KILL $Q 2>/dev/null
    grep -q "PROFILE CHANGES" "$C/calib_$T.log" && python3 "$S/event1_calib.py" || echo "CALIBRATION FAILED: skip it. The stored values drove 9.99 s." ;;
accuracy|speed|race) free; run "$1" "$1_$T" event1_runs ;;
event2) free; "$S/event2_full.sh" "comp_$T"; picture "$C/event2_runs/comp_$T" ;;
level3) free; D=${2:+$C/event2_runs/$2}; D=${D:-$(newest "$C/event2_runs/*/points.bin")}; [ -n "$D" ] || { echo "no saved map"; exit 1; }; echo "Using the map of $(basename "$D")"; run patrol "$(basename "$D")" event2_runs ;;
map) D=$(newest "$C/event[12]_runs/*/points.bin"); echo "newest: $D"; picture "$D" ;;
stop) pkill -KILL -f "lib/mbot_nav/controller_node|robot_characterise.py"; pkill -KILL -f "pad_go.py|pad_stop.py"; pkill -TERM -f "event2_run.sh"; pkill -TERM -f "event2_full.sh"; sleep 9; for p in $(nodes); do kill -KILL "$p" 2>/dev/null; done; sleep .5; [ -z "$(nodes)" ] && echo "everything is stopped" || { echo "still running:"; nodes | xargs ps -o pid,args -p; } ;;
*) sed -n '2,12p' "$0" | cut -c3- ;;
esac
