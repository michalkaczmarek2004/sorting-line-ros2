"""
M1: line logic only (no Gazebo) - line_manager + fake_gate + fake_robot.

- ros2 launch sorting_line sorting_demo.launch.py
- ros2 launch sorting_line sorting_demo.launch.py failure_rate:=0.2
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('sorting_line')
    scenario = LaunchConfiguration('scenario')
    return LaunchDescription([
        DeclareLaunchArgument('scenario',
                              default_value=os.path.join(share, 'config', 'scenario_20.yaml')),
        DeclareLaunchArgument('count', default_value='0', description='0 = whole scenario'),
        DeclareLaunchArgument('failure_rate', default_value='0.0'),
        DeclareLaunchArgument('robot_duration', default_value='2.0'),
        Node(package='sorting_line', executable='line_manager', output='screen',
             parameters=[{'expected_products': LaunchConfiguration('count')}]),
        Node(package='sorting_line', executable='fake_gate', output='screen',
             parameters=[{'scenario_file': scenario, 'count': LaunchConfiguration('count'),
                          'period': 1.0}]),
        Node(package='sorting_line', executable='fake_robot', output='screen',
             parameters=[{'duration': LaunchConfiguration('robot_duration'),
                          'failure_rate': LaunchConfiguration('failure_rate')}]),
    ])
