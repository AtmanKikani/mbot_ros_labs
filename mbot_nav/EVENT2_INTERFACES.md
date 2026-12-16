# Event 2: who talks to whom (2026-12-16)

Flow: map the maze and find the tags (Level 1), return to the start, save. Restart, localise from an unknown pose, visit the tags in ID order, return (Level 3). 10 min for everything. Touching a wall is a failure.

## Frames and pose
- `map` origin = the robot's pose at the first scan of the mapping run, so **the start pose is always (0, 0, 0) in `map`**, also after a restart with the saved map.
- `slam_node` broadcasts `map -> odom` at 50 Hz, stamped slightly ahead of now. So `lookupTransform("map", "base_footprint", tf2::TimePointZero)` combines the last SLAM correction with the newest odometry.
- **No TF until the robot is localised. If the scans or the matching stop, the broadcast stops too.** A `map -> base_footprint` transform with a stamp older than 0.5 s means: stop the robot.

## Topics
| Topic | Type | From -> to | Meaning |
|---|---|---|---|
| `/map` | OccupancyGrid, latched, 2 Hz | slam -> all | 2 cm cells. -1 unknown, 0-49 free, 50-100 wall. Free cells are never exactly 0 |
| `/slam_status` | std_msgs/String, latched | slam -> mission | `mapping`, `searching`, `ambiguous`, `localized`, `lost` |
| `/save_map` | std_srvs/Trigger service | mission -> slam | Writes the map to `run_dir` |
| `/goal_pose` | PoseStamped in `map` | mission or RViz -> navigation | Drive to this exact pose: 1 cm and 1.5 deg |
| `/goal_point` | PoseStamped in `map` | mission -> navigation | Drive near this point (10 cm). Heading doesn't matter, no final turn |
| `/goal_cancel` | std_msgs/Empty | mission -> navigation | Stop and forget the goal |
| `/nav_status` | std_msgs/String, latched, on change and at 2 Hz | navigation -> mission | `<state> <goal stamp in ns>`, state = `idle`, `active`, `reached`, `failed`. The stamp is the goal's `header.stamp`, so an old answer can't be mistaken for a new one |
| `/spin_request` | std_msgs/Float64, rad, signed, may exceed 2 pi | mission -> controller | Turn on the spot by this angle, measured with odometry. Drops any plan |
| `/look_request` | std_msgs/Float64, rad | mission -> controller | Same turn at 0.5 rad/s (`look_speed`), slow enough to read tags on the way |
| `/controller_status` | std_msgs/String, latched, on change and at 2 Hz | controller -> navigation, mission | `idle`, `driving`, `spinning`, `blocked` (emergency stop holds), `stale_pose` |
| `/waypoints` | Pose2DArray, latched | navigation -> controller | The plan. An empty array means stop. The controller ignores plans latched before it started |
| `/tag_obstacles` | geometry_msgs/PoseArray in `map`, latched | mission -> navigation | Tags that may stand free below the lidar. Navigation treats each as an obstacle of 6 cm radius |
| `/detections` + TF `<camera frame> -> tag frame` | apriltag_msgs | apriltag_ros -> mission | Outer tags only, 54 mm detector size (90 mm printed) |

## Files in `run_dir` (parameter of slam_node and event2_mission)
`map.pgm`, `map.yaml`, `points.bin` by slam_node; `tags.csv` (`id,x,y,yaw,count`, tag centre and the direction its face points, in `map`) by the mission.

## Who owns which files
| Part | Files |
|---|---|
| SLAM and localisation | all of `mbot_slam` |
| Safe driving | `obstacle_distance_grid`, `planners/`, `navigation_node`, `controller_node`, `pure_pursuit_controller`, `navigation.launch.py`, `path_planning.launch.py` |
| Exploration and mission | `frontier_explorer`, `exploration_node`, `event2_mission`, `tag_map`, `exploration.launch.py`, `event2.launch.py`, `config/` |
