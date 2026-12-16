#!/usr/bin/env python3
"""The Event 1 runs as they are on the robot, in the simulator (on the PC, changes nothing in mbot_sim):
    cd ~/mbot_home/mbot_sim && source env.sh
    flock /tmp/mbot_sim.lock python ~/mbot_home/mbot_ros_labs/src/scripts/event1_sim.py accuracy|speed|race --seeds 0-5 --level 2 -j 3"""
import os, sys
from pathlib import Path
SIM = Path(os.environ["MBOT_SIM"]); sys.path[:0] = [str(SIM), str(SIM / "tools")]
import run_scenarios as R  # noqa: E402
C, N = "mbot_nav/controller_node --ros-args -p ", "sh:exec python3 {home}/mbot_ros_labs/src/scripts/event1_mission.py --ros-args -p mode:="
def stack(mode, control, extra=(), rest=5): return dict(world="event1", until_rest=rest, duration=150, run=[*({"cmd": c} for c in extra), {"cmd": C + control}, {"cmd": N + mode + " -p run_dir:=/tmp/event1_sim_$ROS_DOMAIN_ID -p line:={home}/mbot_ros_labs/Competition/racelines/event1_cone7_gap5.csv", "delay": 2}])
S = {"accuracy": stack("accuracy", "use_localization:=true -p controller:=pure_pursuit -p mode:=precise", ["mbot_slam/slam_node --ros-args -p run_dir:=/tmp/event1_sim_map"], 8),
     "speed": stack("speed", "controller:=pure_pursuit -p mode:=race"),
     "race": stack("race", "controller:=raceline -p race_margin:=0.95 -p race_accel:=2.5 -p race_decel:=2.0 -p race_end_heading_tolerance:=0.17")}
R.yaml.safe_load = lambda _: S
R.main()
