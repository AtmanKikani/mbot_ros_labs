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
