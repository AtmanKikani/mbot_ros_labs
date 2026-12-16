#!/usr/bin/env bash
# Level 1 mapping, then Level 3, each started by a gamepad button:  event2_full.sh <name>
# Goes on to Level 3 when the map was saved, even if a tag is missing: Level 3 then visits the known ones and searches for the rest. Text: <run folder>/live.log
set -o pipefail
R=${1:?usage: event2_full.sh <name>}; S="$HOME/mbot_ros_labs/src/scripts"; D="$HOME/mbot_ros_labs/Competition/event2_runs/$R"; mkdir -p "$D"; F="$D/live.log"
phase() { echo "=========== $1 ===========" | tee -a "$F"; { python3 "$S/pad_go.py" | "$S/event2_run.sh" "$1" "$R"; } 2>&1 | tee -a "$F"; }
phase map
tail -40 "$F" | grep -q "SUMMARY map .*, map saved" || { echo "No map was saved: not going on to Level 3" | tee -a "$F"; exit 1; }
echo ">>> Now put the robot anywhere in the maze, THEN press a button." | tee -a "$F"
phase patrol
tail -40 "$F" | grep -q "SUMMARY patrol OK"
