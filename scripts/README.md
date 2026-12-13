# Team 5 scripts

Run from any directory after `source ~/mbot_ros_labs/install/setup.bash`. Results go in
`~/mbot_firmware_ros/Checkpoint 1/` (Checkpoint 1 tools) or `~/mbot_ros_labs/Checkpoint N/` (Checkpoint 2 on).

## Checkpoint 1: odometry and motion control
| Script | What it does |
|---|---|
| `odom_calibration.py --dist 2.0 --turns 4` | Drives straight and spins, asks for tape/poster ground truth, prints calibrated `DIFF_WHEEL_RADIUS` / `DIFF_BASE_RADIUS` for `mbot_classic_config.h`. |
| `square_benchmark.py` | Resets odometry, records a square run (with `controller_node` + `square_publisher`), plots it. |
| `yaw_benchmark.py` | Odometry vs gyrodometry heading benchmark against the yaw poster. |

## Checkpoint 2: mapping, localization, SLAM
**Live (robot):**
| Script | What it does |
|---|---|
| `live_run.sh <run_name> [mapping\|slam] [deskew]` | One command for a live run: bringup → reset odometry → mapping or `slam_node` → `foxglove_bridge` → bag record. You drive separately (teleop, or `controller_node` + `maze_publisher [-p leg:=out\|return\|both]`). Press Enter on the start mark: it logs odometry vs your tape-measured offset, saves the map, and shuts down (bag closed first). Output: `~/mbot_ros_labs/Checkpoint 2/live/<run_name>/`; refuses to overwrite an existing run. |

**Offline (bags). All use an isolated `ROS_DOMAIN_ID` and never play `/cmd_vel`, so they are safe with the robot plugged in:**
| Script | What it does |
|---|---|
| `bag_mapping.sh <out_dir> <name> [deskew] [bag] [mapping\|slam]` | Plays a bag (a name under `src/mbot_rosbags/` or a path to any bag dir) through `mapping_node` or `slam_node` and saves the map. `RATE=2` env var plays faster (fine for mapping; use 1 for SLAM so it gets real-time CPU per scan). |
| `bag_localization.sh <out_dir> <num_particles> [bag]` | Runs `localization_node` on `maze1` with N particles; logs `PF_TIMING` and records estimated + AMCL poses. |
| `eval_localization.py <out.png> <map_bag> <pf_N_poses>...` | Estimated vs AMCL path: RMSE, max error, plot over the map (odometry dead reckoning shown for comparison). |
| `compare_maps.py <out.png> <ref.yaml> <map.yaml>...` | Scores saved maps against a reference map: precision/recall of occupied cells within ±5 cm; side-by-side plot. |
| `deskew_timing_sweep.py <bag_dir>` | Replays a bag in numpy under different lidar ray-timing models (order, time offset) and scores map sharpness and distance to the reference map. This is how the reversed/centred lidar timing was found. |

## Competition prep: IMU calibration, drive characterisation and fusion design
These scripts live on the `characterisation-testing` branch. Data goes in `~/mbot_ros_labs/Competition/imu_cal/`
(outside the git repo). That folder's README lists the sessions recorded on 2026-12-13 and their conclusions.

| Script | What it does |
|---|---|
| `imu_calibration.py static --duration 300` | Robot still: records every IMU, odometry, encoder, battery and magnetometer stream, plus a ros2 bag (everything except lidar/camera). For bias, noise and Allan deviation. |
| `imu_calibration.py spin --rates 0.5,1.5,3.0 --turns 3` | On the yaw poster: N turns CCW and CW at each rate, with 5 s still windows before and after. Asks for the signed poster reading (CCW +) before and after each trial. |
| `imu_calibration.py straight --dist 2.0 --mark-sep <m> --front-to-axle <m> [--profiles v:acc:dec,...] [--repeats N]` | On a tape line: drives each profile, alternating forward and backward, with wz = 0. Asks for the front mark's tape reading (m) and both marks' sideways offsets (**cm**, + = left looking towards increasing tape numbers). Refuses robot dimensions over 1 m (typed in mm). |
| `analyze_imu.py <session>... --out <dir>` | Rates/timing, static noise (Allan deviation and PSD on evenly binned data), spin scale factors (gyro, `/odom`, `/gyrodom`, BHI160 orientations, compass), straight and braking errors, and the noise numbers for the fusion filter. Writes `summary.txt` and `plots/`. Pass static, spin and straight sessions together. |
| `mag_live_check.py` | 45 s live compass check: rotate the robot by hand, then hold still. Prints field, status and the fitted circle. |
| `fw_timing_check.py` | 20 s listen-only check of firmware timing: control-loop jitter (encoder `delta_time`) and publish rates. Use after flashing a new build. |

**Firmware facts the analysis relies on:**
- The BHI160 runs at 200 Hz. The 100 Hz loop copies the latest sample.
- `/imu` is published by a 120 Hz timer that actually reaches only 70-75 Hz, so samples are uneven and some repeat; the analysis de-duplicates and bins them.
- Gyro range is 250 deg/s: spins are refused above 4.0 rad/s.
- The magnetometer build (`/imu_mag`, `/imu_rv`) is on the `characterisation-testing` branch of `mbot_firmware_ros`.
- Restore point: `~/fw_backup/mbot_classic_ros_pre_mag_build20261110.uf2`.
