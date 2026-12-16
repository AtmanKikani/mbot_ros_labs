"""Event 1. Start the lidar first: ros2 launch mbot_bringup mbot_bringup.launch.py
    ros2 launch mbot_nav event1.launch.py mode:=accuracy run_dir:=/path   follow the path with SLAM, save the map
    ros2 launch mbot_nav event1.launch.py mode:=speed                     announced path, race mode
    ros2 launch mbot_nav event1.launch.py mode:=race                      planned racing line
Everything stops when the run is over. Normally started by scripts/comp.sh."""
import json
import os
import sys
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

LABS = os.path.expanduser('~/mbot_ros_labs')
# The racing line and the settings of the 9.99 s run of 2026-12-15
FAST = {'controller': 'raceline', 'race_margin': 0.95, 'race_accel': 2.5, 'race_decel': 2.0, 'race_end_heading_tolerance': 0.17}


def setup(context):
    mode, run_dir, line = (os.path.expanduser(LaunchConfiguration(k).perform(context)) for k in ('mode', 'run_dir', 'line'))
    if mode == 'accuracy':
        nodes = [Node(package='mbot_slam', executable='slam_node', name='slam_node', output='screen', parameters=[{'mode': 'slam', 'run_dir': run_dir, 'map_size': 6.0, 'map_resolution': 0.015, 'clean_map': True}])]
        control = {'use_localization': True, 'controller': 'pure_pursuit', 'mode': 'precise'}
    elif mode == 'speed':
        nodes, control = [], {'controller': 'pure_pursuit', 'mode': 'race'}
    elif mode == 'race':
        nodes, control = [], dict(FAST)
        calib = os.path.join(LABS, 'Competition', 'event1_calib.json')       # written by comp.sh calib
        if os.path.exists(calib):
            c = json.load(open(calib)); control.update(race_wheel_top_left=float(c['top_left']), race_wheel_top_right=float(c['top_right']))
    else:
        raise RuntimeError(f"mode must be accuracy, speed or race, not '{mode}'")
    mission = ExecuteProcess(cmd=[sys.executable, os.path.join(LABS, 'src', 'scripts', 'event1_mission.py'), '--ros-args', '-p', f'mode:={mode}', '-p', f'run_dir:={run_dir}', '-p', f'line:={line}'],
                             name='event1_mission', output='screen')
    return nodes + [Node(package='mbot_nav', executable='controller_node', name='controller_node', output='screen', parameters=[control]), mission,
                    RegisterEventHandler(OnProcessExit(target_action=mission, on_exit=[EmitEvent(event=Shutdown(reason='run over'))]))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='accuracy', description='accuracy, speed or race'),
        DeclareLaunchArgument('run_dir', default_value=os.path.join(LABS, 'Competition', 'event1_runs', 'latest')),
        DeclareLaunchArgument('line', default_value=os.path.join(LABS, 'Competition', 'racelines', 'event1_cone7_gap5.csv')),
        OpaqueFunction(function=setup),
    ])
