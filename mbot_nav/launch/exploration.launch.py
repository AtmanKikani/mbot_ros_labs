from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='mbot_slam', executable='slam_node', name='slam_node', output='screen'),
        Node(package='mbot_nav', executable='navigation_node', name='navigation_node', output='screen',
             parameters=[{'pose_source': 'tf'}]),
        Node(package='mbot_nav', executable='controller_node', name='controller_node', output='screen',
             parameters=[{'use_localization': True, 'controller': 'pure_pursuit', 'mode': 'precise'}]),
        Node(package='mbot_nav', executable='exploration_node', name='exploration_node', output='screen'),
    ])
