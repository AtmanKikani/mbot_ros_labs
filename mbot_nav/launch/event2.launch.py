"""Event 2. Start the lidar first: ros2 launch mbot_bringup mbot_bringup.launch.py
    ros2 launch mbot_nav event2.launch.py mode:=map run_dir:=/path/to/run       explore, find tags, return, save
    ros2 launch mbot_nav event2.launch.py mode:=patrol run_dir:=/path/to/run    unknown pose: localise, visit tags, return
Use the same run_dir for both. Everything stops when the mission is over."""
import os
from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def setup(context):
    mode = LaunchConfiguration('mode').perform(context)
    run_dir = os.path.expanduser(LaunchConfiguration('run_dir').perform(context))
    if mode not in ('map', 'patrol'):
        raise RuntimeError(f"mode must be map or patrol, not '{mode}'")
    if mode == 'patrol' and not os.path.exists(os.path.join(run_dir, 'points.bin')):
        raise RuntimeError(f'no saved map in {run_dir}: run mode:=map with the same run_dir first')
    camera = IfCondition(LaunchConfiguration('camera'))
    raw = [('image', '/camera/image_raw'), ('camera_info', '/camera/camera_info')]
    mission = Node(package='mbot_nav', executable='event2_mission', name='event2_mission', output='screen',
                   parameters=[{'mode': mode, 'run_dir': run_dir, 'expected_tags': int(LaunchConfiguration('expected_tags').perform(context)),
                                'exposure_us': int(LaunchConfiguration('exposure_us').perform(context))}])
    return [
        Node(package='mbot_slam', executable='slam_node', name='slam_node', output='screen',
             parameters=[{'mode': 'slam' if mode == 'map' else 'localize', 'run_dir': run_dir, 'clean_copy': True}]),
        Node(package='mbot_nav', executable='navigation_node', name='navigation_node', output='screen',
             parameters=[{'pose_source': 'tf'}]),
        Node(package='mbot_nav', executable='controller_node', name='controller_node', output='screen',
             parameters=[{'use_localization': True, 'controller': 'pure_pursuit', 'mode': 'precise'}]),
        Node(package='camera_ros', executable='camera_node', name='camera', output='screen', condition=camera,
             parameters=[PathJoinSubstitution([FindPackageShare('mbot_vision'), 'config', 'camera.yaml'])] if
             LaunchConfiguration('camera').perform(context).lower() in ('true', '1') else []),
        Node(package='image_proc', executable='rectify_node', name='rectify_node', output='screen', condition=camera, remappings=raw),
        Node(package='apriltag_ros', executable='apriltag_node', name='apriltag_node', output='screen', condition=camera,
             additional_env={'LD_PRELOAD': os.path.join(get_package_prefix('mbot_nav'), 'lib', 'mbot_nav', 'libfewer_bits.so')},   # else it takes 4.5 GB
             remappings=[('image_rect', '/image_rect'), ('camera_info', '/camera/camera_info')],
             parameters=[PathJoinSubstitution([FindPackageShare('mbot_nav'), 'config', 'tags_event2.yaml'])]),
        mission,
        RegisterEventHandler(OnProcessExit(target_action=mission, on_exit=[EmitEvent(event=Shutdown(reason='mission over'))])),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='map', description='map or patrol'),
        DeclareLaunchArgument('run_dir', default_value='~/mbot_ros_labs/Competition/event2_runs/latest'),
        DeclareLaunchArgument('camera', default_value='true', description='start the camera and the tag detector'),
        DeclareLaunchArgument('expected_tags', default_value='4'),
        DeclareLaunchArgument('exposure_us', default_value='8333', description='camera shutter time, 0 = automatic'),
        OpaqueFunction(function=setup),
    ])
