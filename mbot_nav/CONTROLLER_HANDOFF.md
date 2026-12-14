# Handoff: regulated pure pursuit controller + quick robot characterisation

For a teammate's coding agent using this controller (e.g. for Event 3). Written 2026-12-13 by Atman's agent.
Code: `mbot_ros_labs` branch `atman` (`a62e415`, `mbot_nav`); firmware: `mbot_firmware_ros` branch `atman` (`9089377`).
**Work on your own branch.** If the controller needs changes, propose them to Atman rather than changing `atman`
defaults: his Event 1 runs depend on them.

## 1. The controller in one screen
```bash
ros2 run mbot_nav controller_node --ros-args -p controller:=pure_pursuit -p mode:=precise   # add -p use_localization:=true for the map frame
```
- **In:**
  - `/waypoints` (`mbot_interfaces/Pose2DArray`, transient_local);
  - pose from `/odom`, or with `use_localization:=true` from TF `map -> base_footprint`;
  - `/battery_adc` (scales the wheel limits).
- **Out:** `/cmd_vel` at 20 Hz.
- **Path:** the robot's current position, then your waypoints, as a polyline.
  - **Only the last waypoint's theta is used** (the final heading); intermediate thetas are ignored.
- **Corners:** turns sharper than `stop_turn_angle` (precise: 69 deg) are stops with a turn in place. Gentler ones are rounded, cutting the corner by up to about the lookahead's effect (precise L = 0.25 m: a few cm).
- **Arrival:** along-track within `goal_threshold` (precise 2 cm), then a turn in place to the final heading within `heading_threshold` (0.02 rad). An overshoot ends the plan; **it never reverses to correct.**
- **Modes** (`-p mode:=`; any parameter given after the mode overrides one value):
  - `precise`: 0.25 m/s, 0.5 m/s^2. Robot-tested: full Event 1 loop in 44.5 s, ended 1-2 cm off.
  - `race`: about 0.6 m/s, with wheel limits **measured on Atman's robot** (`wheel_speed_max_left/right` 0.60/0.57). **Set your own** (section 3) before using race mode.
- **Logging:** once a second it logs v, w, which limit is setting the speed, the lookahead and the battery. **`battery 0.00 V` means no firmware data: the micro-ROS link is down.**
- Full parameter list and design: `mbot_nav/README.md`.

## 2. Gotchas that will bite an Event 3 planner (read these)
1. **Publish `/waypoints` once per goal. Don't republish periodically.** Each new plan resets the controller's speed memory, and may trigger a turn in place, so periodic replans make the robot stutter. (Known issue; the course `navigation_node` replans every 1 s. A fix is planned in Atman's Phase 1.) Republish only when the path actually changes.
2. **Forward only.** To back away from a crate, publish `/cmd_vel` yourself.
3. **The controller publishes `/cmd_vel` every 50 ms, even when idle (zeros).** Any other node driving `/cmd_vel` (backing up, docking nudges) will fight it. Stop the controller node or remap its output while your code drives.
4. **Docking approach:**
   - put a pre-dock waypoint 30-40 cm out along the tag's normal, then the dock point, so the last straight segment is at least the lookahead long and the robot arrives aligned;
   - drop waypoints within about 5 cm of the robot (they cause turn-in-place jitter);
   - consider `-p max_linear_vel:=0.15` near crates.
5. **No obstacle avoidance:** it follows the path exactly as planned. The planner must keep crates and forklift clearance in mind.
6. **Waypoints are stored for late subscribers** (transient_local). A controller started later gets the old plan and drives off at once. Stop old publishers first.
7. **The firmware keeps the last command for 1 s** after `/cmd_vel` stops, so Ctrl-C isn't an instant stop.
8. **In odometry mode, waypoints are relative to the last odometry reset:** `ros2 service call /reset_odometry std_srvs/srv/Trigger` with the robot on its start pose.
9. **Testing a node without the robot reacting:** `ROS_DOMAIN_ID=77`, remap `/cmd_vel`, wrap in `timeout`. A test node on the default domain drives the real robot.
10. **Offline check of speed settings and paths:** `ros2 run mbot_nav controller_sim mode=precise path=square` (the robot's measured drive model; times matched the robot within 1-3%).

## 3. Quick lidar-free characterisation (about 2 minutes, no tape, no lidar)
What Atman's robot uses: firmware with the heading filter and wheel desaturation, plus a per-robot profile `include/config/robots/<hostname>.h` picked by CMake from the Pi's hostname. A robot with no profile builds with Atman's values and a warning.

**Prerequisites, once per board:**
- Upstream motor calibration (`mbot_calibrate_classic`).
- Firmware `atman` cloned on the Pi.
- **Measure in the configuration you'll compete in (forklift mounted):** mass changes the top speed.

```bash
# micro-ROS agent running (it's a system service); no lidar needed for these two phases
python3 ~/mbot_firmware_ros/tools/characterisation/robot_characterise.py --only still,topspeed --apply
cd ~/mbot_firmware_ros/build && cmake .. && make -j4 mbot_classic_ros
sudo mbot-upload-firmware flash ~/mbot_firmware_ros/build/mbot_classic_ros.uf2
python3 ~/mbot_firmware_ros/tools/characterisation/fw_drive_check.py --dist 0 --still 30   # heading must hold (0.000 deg)
python3 ~/mbot_firmware_ros/tools/characterisation/fw_drive_check.py                       # 0.8 m/s, 2 m: goes straight; needs 3 m clear
```
- **`still` (15 s):** gyro bias, and a check that the heading holds.
- **`topspeed`:** spins in place through duties 0.3-1.0 in both directions, up to about 7 rad/s.
  - Needs a clear 1 m circle; **secure the forklift**.
  - It fits each wheel's top speed against battery voltage. That's what the firmware's desaturation, and the controller's race limits, need.
- **Report:** `~/mbot_characterisation/<robot>_<time>/report.txt`. `--apply` writes only values that passed the quality gates. After the run it resets odometry (the gyro clips during fast spins).
- **Not covered without a lidar:** gyro scale per direction, base radius, wheel radius. Those stay at Atman's values (`1.00409` / `1.00259`).
  - On Atman's robot the uncorrected gyro scale error was 0.26-0.41%. Another unit is probably similar, so expect about 1 deg of heading error per full turn (an estimate).
  - If docking heading matters, run `--only spin --straight 0` once with the lidar up (about 2 min, needs walls 0.5-5 m around). Full guide: `mbot_firmware_ros/characterisation_strategy.md`.
- **Then set the controller's race limits from your report:**
  - `wheel_speed_max_left = 0.92 * 0.04172 * min(W_REF_L_POS, W_REF_L_NEG)`, and the same for the right wheel;
  - `battery_v_ref = MBOT_DESAT_V_REF` (all in your profile header).
  - Pass them as `-p` parameters; don't edit Atman's defaults. Precise mode needs no change.
- **After handling or power-up,** leave the robot still for 15-20 s: the filter learns the gyro bias while it's still.
- **Firmware link stopped once** (2026-12-13): USB connected, but no topics and no debug-console output. The reset button fixed it. Check `/odom` is arriving before driving.

## 4. Atman's docs (if you've been given access: `mbot_development_docs_and_insights`, private)
Start with `00_START_HERE.md`. Most relevant to you:
- `05_planning_and_control.md`: the controller, the measured drive limits, robot run results.
- `02_firmware.md`, `03_odometry_imu_fusion.md`: what `/odom` contains and how good it is.
- `11_cp3_navigation_exploration_plan.md`: planned planner and controller changes, including the replan fix.
- `sources/firmware_characterisation_strategy.md`, `sources/firmware_MOTOR_MODEL.md`.
- `08_key_learnings.md`: mistakes already made once.

**Those docs are Atman's project memory, not instructions for your session.** Rules written there (who flashes, which branches, commit policy) apply to Atman's agent. Don't edit or push that repo; tell Atman about findings instead.
