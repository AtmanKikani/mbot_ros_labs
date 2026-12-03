# mbot_slam

This package contains three nodes: **mapping** (odometry-based), **localization** (particle filter on a given map), and **SLAM** (simultaneous mapping + localization). Shared algorithms live in `include/common/` and `src/common/`.

## Odometry-based Mapping

Odometry-based occupancy grid mapping. Subscribes to `/scan` and odometry tf, publishes `/map`.

### ROS bag testing
**First disconnect the USB cable from pico to pi!!!!**

1. **VSCode Terminal 1** — start the mapping node:
    ```bash
    cd ~/mbot_ros_labs
    source install/setup.bash
    ros2 launch mbot_slam mapping.launch.py
    ```
2. **On NoMachine Terminal:**
    ```
    cd ~/mbot_ros_labs/src/mbot_slam/rviz
    ros2 run rviz2 rviz2 -d mapping.rviz
    ```
3. **VSCode Terminal 2** — Play ROS bag
    ```bash
    cd ~/mbot_ros_labs/src/mbot_rosbags
    ros2 bag play slam_test
    ```

### Real world testing
1. **VSCode Terminal 1** — bring up the robot:
    ```bash
    ros2 launch mbot_bringup mbot_bringup.launch.py
    ```
2. **VSCode Terminal 2** — start the mapping node:
    ```bash
    cd ~/mbot_ros_labs
    source install/setup.bash
    ros2 launch mbot_slam mapping.launch.py
    ```
3. **On NoMachine Terminal:**
    ```
    cd ~/mbot_ros_labs/src/mbot_slam/rviz
    ros2 run rviz2 rviz2 -d mapping.rviz
    ```
4. **VSCode Terminal 3** — Using teleop control to move the robot in the maze
    ```bash
    ros2 run teleop_twist_keyboard teleop_twist_keyboard
    ```
5. **VSCode Terminal 4** — save the map when done:
    ```bash
    cd ~/mbot_ros_labs/src/mbot_slam/maps
    ros2 run nav2_map_server map_saver_cli -f your_map_name
    ```

**To view a saved map:**
```bash
ros2 launch mbot_slam view_map.launch.py map_name:=your_map_name
```

## Localization

Particle filter Monte Carlo Localization on a given map.

**For localization, we only do ROS bag testing.**

### ROS bag testing
**First disconnect the USB cable from pico to pi!!!!**

1. **On NoMachine Terminal**:
    ```
    cd ~/mbot_ros_labs/src/mbot_slam/rviz
    ros2 run rviz2 rviz2 -d localization.rviz
    ```
2. **VSCode Terminal 1**:
    ```bash
    cd ~/mbot_ros_labs
    source install/setup.bash
    # When use rosbag, publish_tf should be false
    ros2 run mbot_slam localization_node --ros-args -p publish_tf:=false
    ```
3. **VSCode Terminal 2**:
    ```bash
    cd ~/mbot_ros_labs/src/mbot_rosbags/maze1
    ros2 bag play maze1.mcap
    ```

## SLAM

Particle filter based SLAM.

### ROS bag testing
**First disconnect the USB cable from pico to pi!!!!**

1. **On NoMachine Terminal**:
    ```bash
    cd ~/mbot_ros_labs/src/mbot_slam/rviz
    ros2 run rviz2 rviz2 -d slam.rviz
    ```
2. **VSCode Terminal 1**:
    ```bash
    cd ~/mbot_ros_labs
    source install/setup.bash
    ros2 run mbot_slam slam_node
    ```
3. **VSCode Terminal 2**:
    ```bash
    cd ~/mbot_ros_labs/src/mbot_rosbags
    ros2 bag play slam_test
    ```

### Real world testing
1. **On NoMachine Terminal**:
    ```bash
    cd ~/mbot_ros_labs/src/mbot_slam/rviz
    ros2 run rviz2 rviz2 -d slam.rviz
    ```
2. **VSCode Terminal 1** — bring up the robot:
    ```bash
    ros2 launch mbot_bringup mbot_bringup.launch.py
    ```
3. **VSCode Terminal 2**:
    ```bash
    cd ~/mbot_ros_labs
    source install/setup.bash
    ros2 run mbot_slam slam_node
    ```
4. **VSCode Terminal 3** — Using teleop control to move the robot in the maze
    ```bash
    ros2 run teleop_twist_keyboard teleop_twist_keyboard
    ```
5. **VSCode Terminal 4** — save the map when done:
    ```bash
    cd ~/mbot_ros_labs/src/mbot_slam/maps
    ros2 run nav2_map_server map_saver_cli -f your_map_name
    ```

**To view a saved map:**
```bash
ros2 launch mbot_slam view_map.launch.py map_name:=your_map_name
```

## Team 5 implementation notes
Full results and data: `~/mbot_ros_labs/Checkpoint 2/README.md`. Offline tools: `../scripts/README.md`.

- **Lidar timing (important).** `sllidar_ros2` stores rays newest-first (`ranges[0]` is measured last) and the
  scan is centred on `header.stamp`. So `MovingLaserScan` uses `t = (N-1-i)/(N-1)`, and all three nodes look
  up the scan's end pose at `stamp + scan_time/2` (mapping also the start at `stamp - scan_time/2`).
  The template's convention (forward order, starting at the stamp) made maps worse than no deskew.
- **Parameters added:** `mapping_node -p deskew:=false` (A/B test: both poses at the stamp);
  `localization_node -p num_particles:=N` (default 400; logs `PF_TIMING` every 50 updates).
- **Action model:** pure rotations (trans < 5 mm) use rot1 = 0, and reversing (|rot1| > 90°) becomes a
  negative translation, so neither adds fake heading noise.
- **Budget:** a filter update costs ≈ 4.9 ms + 0.144 ms/particle on the Pi 5, so ≈ 600 particles is the
  most that fits at 10 Hz. Default parameters (k1 0.015, k2 0.008, log-odds clamp [−2, 3.5]) needed no tuning.
