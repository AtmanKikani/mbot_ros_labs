# mbot_nav

Navigation package with path planning, autonomous exploration, and motion control.
Planners live in `include/planners/`, controllers in `include/controllers/`.


## Controller

We provide implementations of common robotic motion control strategies:
- RTR (Rotate-Translate-Rotate) Controller: A point-to-point state machine, rotating to face the goal, driving straight, and a final rotation to the target orientation.
- Pure Pursuit Controller: A path-following lateral controller. It provides continuous, smooth steering by calculating the circular arc required to reach a "look-ahead" point on a predefined path.
- Example Controller: A template for implementing custom control laws.

Controllers subscribes to `/waypoints`, publishes `/cmd_vel`.

1. Both controllers are compiled in; choose one at runtime (Team 5 change, default `rtr`):
    ```bash
    cd ~/mbot_ros_labs
    source install/setup.bash
    ros2 run mbot_nav controller_node                                         # RTR
    ros2 run mbot_nav controller_node --ros-args -p controller:=pure_pursuit  # Pure pursuit
    ```
    Shared parameters: `max_linear_vel`, `max_angular_vel`, `kp_angular`, `max_{linear,angular}_{accel,decel}`.
    Add `-p use_localization:=true` to drive on the SLAM/MCL pose.
2. **Regulated pure pursuit, two modes** (Team 5, 2026-12-13). `-p mode:=precise|race` sets every pure pursuit default;
    any parameter given after it overrides one value.
    - `precise` (default): 0.25 m/s, accel 0.5 m/s^2, stops and turns in place at corners sharper than ~70 deg.
      Clean straight lines and in-place turns for odometry, SLAM, exploration and the accuracy run.
    - `race`: rounds every corner except U-turns at the measured envelope. Wheel limits L 0.60 / R 0.57 m/s at
      9.45 V, scaled down with the live battery voltage (`/battery_adc`). Adaptive lookahead 0.7 s x v
      (0.25-0.45 m), 0.1 s latency compensation, braking 1 m/s^2 into corners and stops.
    - Regulation (both modes): the forward speed is the lowest of the cruise speed, each wheel's top speed on this
      arc (`v (1 -/+ B kappa)`), `max_angular_vel / |kappa|`, `sqrt(max_lateral_accel / |kappa|)`, a corner preview
      (brake so the robot enters each rounded corner at its allowed speed), and braking to the next stop.
      The node logs once a second which of these is limiting (`limit: wheel_right`, `corner`, ...).
    - Parameters: `lookahead`, `lookahead_time` (0 = fixed lookahead), `lookahead_min/max`,
      `wheel_speed_max_left/right`, `battery_v_ref`, `battery_v_stall`, `base_radius`, `max_lateral_accel`, `latency`,
      `stop_turn_angle`, `corner_preview`, `goal_threshold`, `heading_threshold`.
    - Unchanged from the CP3 version: it steers along the arc to the lookahead point, slows down instead of clipping
      the turn rate, turns in place at the start, at stop vertices and for the final heading. Intermediate waypoint
      thetas are ignored; the last one is used.
3. Test with a square trajectory publisher
    ```bash
    cd ~/mbot_ros_labs
    source install/setup.bash
    ros2 run mbot_nav square_publisher
    ```
4. Event 1 path (24 ft loop, robot on Start facing the first leg). `scale:=0.5` gives a half-size practice copy:
    ```bash
    ros2 run mbot_nav controller_node --ros-args -p controller:=pure_pursuit -p mode:=race
    ros2 run mbot_nav event1_publisher        # -p loops:=2, -p final_theta_deg:=-90.0, -p scale:=0.5
    ```
5. **Event 1 speed run, planned racing line** (Team 5, 2026-12-15; run on the robot at full speed). Cuts the 7.32 m path to about
    5.5 m around the cones. `controller:=raceline` tracks the line's curvature directly instead of chasing a lookahead point.
    ```bash
    python3 src/mbot_nav/scripts/event1_raceline.py --start-heading 0 --clearance 0.05 --cone-radius 0.035 --out line.csv --plot line.png
    ros2 run mbot_nav raceline_sim file=line.csv runs=1000        # chance of hitting a cone with realistic errors
    ros2 run mbot_nav controller_node --ros-args -p controller:=raceline -p race_speed_scale:=0.6
    ros2 run mbot_nav raceline_publisher --ros-args -p file:=$PWD/line.csv
    ```
    It refuses to start unless the robot is within 5 cm / 10 deg of the line's start (call `/reset_odometry` first), and
    stops if it gets 10 cm off the line or `/odom` goes quiet. It ends near Start with a short turn in place.
    Needs SciPy. Parameters: `race_*` (see `raceline_controller.hpp`). The speeds follow the live battery voltage.
6. Offline simulation with the measured drive model (wheel lag 0.1 s, battery-dependent top speed, firmware
    desaturation, 0.42% wheel mismatch, 18 Hz delayed /odom). It runs the real controller code; no robot needed:
    ```bash
    ros2 run mbot_nav controller_sim path=event1 mode=race          # path=square, vbat=8.0, tau=0.2, csv=/path/out.csv
    ros2 run mbot_nav controller_sim mode=race lookahead_time=0.9   # any controller parameter as name=value
    ```
    Event 1, simulated: race 15.0 s (cones >= 27 cm away, stop 2 cm from the goal); precise 44 s.
## Navigation

### Test planners offline

Visualize planned path on a saved map without moving the robot.
1. Select planners in `navigation_node.cpp`
    ```cpp
    // To switch planners, change the include and the type of Planner below.
    #include "planners/astar_planner.hpp"
    // #include "planners/theta_star_planner.hpp"
    // #include "planners/example_planner.hpp"

    using Planner = AStarPlanner;
    // using Planner = ThetaStarPlanner;
    // using Planner = ExamplePlanner;
    ```
2. Run the launch file, 
    ```bash
    cd ~/mbot_ros_labs
    source install/setup.bash
    ros2 launch mbot_nav path_planning.launch.py map_name:=maze1
    ```
3. Open RViz
    ```bash
    cd ~/mbot_ros_labs/src/mbot_nav/rviz
    ros2 run rviz2 rviz2 -d path_planning.rviz
    ```
4. Set **2D Pose Estimate** then **2D Goal Pose** in RViz you should see planned path show up.


### Test navigation (robot follows planned path) by launch file

Robot drives to a goal using a saved map and particle-filter localization.

1. Bring up the mbot:
    ```bash
    ros2 launch mbot_bringup mbot_bringup.launch.py
    ```
2. Launch navigation (map server + localization + planner + controller):
    ```bash
    cd ~/mbot_ros_labs
    source install/setup.bash
    ros2 launch mbot_nav navigation.launch.py map_name:=your_map
    ```
3. Open RViz, set **2D Pose Estimate** (needed by the particle filter), then **2D Goal Pose**:
    ```bash
    cd ~/mbot_ros_labs/src/mbot_nav/rviz
    ros2 run rviz2 rviz2 -d path_planning.rviz
    ```

### Test navigation (robot follows planned path) by individual commands
1. Bring up the mbot:
    ```bash
    ros2 launch mbot_bringup mbot_bringup.launch.py
    ```
2. Launch the map server:
    ```bash
    cd ~/mbot_ros_labs
    source install/setup.bash
    ros2 launch mbot_nav path_planning.launch.py map_name:=your_map pose_source:=tf
    ```
3. Run the localization node:
    ```bash
    cd ~/mbot_ros_labs
    source install/setup.bash
    ros2 run mbot_slam localization_node --ros-args -p publish_tf:=true
    ```
4. Run the controller:
    ```bash
    cd ~/mbot_ros_labs
    source install/setup.bash
    ros2 run mbot_nav controller_node --ros-args -p use_localization:=true
    ```
5. Open RViz, set **2D Pose Estimate**, then **2D Goal Pose**:
    ```bash
    cd ~/mbot_ros_labs/src/mbot_nav/rviz
    ros2 run rviz2 rviz2 -d path_planning.rviz
    ```


## Exploration (robot maps and explores autonomously)

Robot builds the map with SLAM while navigating to frontier goals. Frontier Explorer using a Wavefront-style Breadth-First Search (BFS).

### Run by launch file
1. Bring up the mbot:
    ```bash
    ros2 launch mbot_bringup mbot_bringup.launch.py
    ```
2. Launch exploration (SLAM + planner + controller + frontier explorer):
    ```bash
    cd ~/mbot_ros_labs
    source install/setup.bash
    ros2 launch mbot_nav exploration.launch.py
    ```
3. Open RViz to watch the map grow:
    ```bash
    cd ~/mbot_ros_labs/src/mbot_nav/rviz
    ros2 run rviz2 rviz2 -d path_planning.rviz
    ```

### Run by individual commands
1. Bring up the mbot:
    ```bash
    ros2 launch mbot_bringup mbot_bringup.launch.py
    ```
2. Run the SLAM node:
    ```bash
    cd ~/mbot_ros_labs
    source install/setup.bash
    ros2 run mbot_slam slam_node
    ```
3. Run the navigation node (TF mode, SLAM provides the pose):
    ```bash
    cd ~/mbot_ros_labs
    source install/setup.bash
    ros2 run mbot_nav navigation_node --ros-args -p pose_source:=tf
    ```
4. Run the controller:
    ```bash
    cd ~/mbot_ros_labs
    source install/setup.bash
    ros2 run mbot_nav controller_node --ros-args -p use_localization:=true
    ```
5. Run the exploration node:
    ```bash
    cd ~/mbot_ros_labs
    source install/setup.bash
    ros2 run mbot_nav exploration_node
    ```
6. Open RViz to watch the map grow:
    ```bash
    cd ~/mbot_ros_labs/src/mbot_nav/rviz
    ros2 run rviz2 rviz2 -d path_planning.rviz
    ```
