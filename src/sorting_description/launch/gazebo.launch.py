"""Start Gazebo Harmonic with the production line world and the ROS <-> Gazebo bridge."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('sorting_description')
    world = os.path.join(pkg, 'worlds', 'production_line.sdf')
    bridge_cfg = os.path.join(pkg, 'config', 'bridge.yaml')

    gui = LaunchConfiguration('gui')
    # -r: run immediately, -s: server only (no GUI window), --headless-rendering: cameras without a display
    gz_args = PythonExpression([
        "'-r -v 2 ", world, "' + ('' if '", gui, "' == 'true' else ' -s --headless-rendering')"
    ])

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo GUI'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(pkg, 'models')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items(),
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='gz_bridge',
            parameters=[{'config_file': bridge_cfg, 'use_sim_time': True}],
            output='screen',
        ),
    ])
