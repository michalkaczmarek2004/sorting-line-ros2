"""
Full simulation: Gazebo line + sensors + line logic + robot (MoveIt or fake).

- ros2 launch sorting_line sim.launch.py                       # arm + MoveIt 2, camera gate
- ros2 launch sorting_line sim.launch.py robot:=fake           # no arm (M4/M5), products removed
- ros2 launch sorting_line sim.launch.py gate_mode:=scenario   # quality from scenario, no OpenCV
- ros2 launch sorting_line sim.launch.py count:=5 gui:=false rviz:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
import yaml


def generate_launch_description():
    share = get_package_share_directory('sorting_line')
    params = os.path.join(share, 'config', 'line.yaml')
    sim = {'use_sim_time': True}
    robot = LaunchConfiguration('robot')
    count = LaunchConfiguration('count')
    use_moveit = IfCondition(PythonExpression(["'", robot, "' == 'moveit'"]))
    use_fake = UnlessCondition(PythonExpression(["'", robot, "' == 'moveit'"]))

    def line_manager(context):
        # FINISHED + summary after the whole scenario (or after `count` products)
        n = int(count.perform(context))
        if n <= 0:
            with open(LaunchConfiguration('scenario').perform(context), encoding='utf-8') as f:
                n = len(yaml.safe_load(f).get('products', []))
        return [node('line_manager', extra={'expected_products': n})]

    def node(executable, name=None, extra=None, **kw):
        return Node(package='sorting_line', executable=executable, name=name or executable,
                    parameters=[params, sim] + ([extra] if extra else []), output='screen',
                    **kw)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('sorting_description'), 'launch', 'gazebo.launch.py')),
        launch_arguments={'gui': LaunchConfiguration('gui')}.items())

    robot_stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('sorting_robot_config'), 'launch', 'robot.launch.py')),
        launch_arguments={'rviz': LaunchConfiguration('rviz')}.items(),
        condition=use_moveit)

    line_nodes = [
        node('conveyor_driver'),
        node('presence_sensor', 'gate_presence'),
        node('presence_sensor', 'pick_zone_presence'),
        node('gate_detector', extra={'mode': LaunchConfiguration('gate_mode')}),
        node('bin_monitor'),
        OpaqueFunction(function=line_manager),
        node('robot_executor', condition=use_moveit),
        node('fake_robot', extra={'remove_product': True, 'duration': 2.0},
             condition=use_fake),
    ]
    spawner = node('product_spawner', extra={
        'scenario_file': LaunchConfiguration('scenario'), 'count': count,
        # with the arm, wait until MoveIt is up before the first product arrives
        'start_delay': PythonExpression(["40.0 if '", robot, "' == 'moveit' else 3.0"])})

    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='moveit', description='moveit | fake'),
        DeclareLaunchArgument('gate_mode', default_value='camera',
                              description='camera | scenario'),
        DeclareLaunchArgument('scenario',
                              default_value=os.path.join(share, 'config', 'scenario_20.yaml')),
        DeclareLaunchArgument('count', default_value='0', description='0 = whole scenario'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        gazebo,
        robot_stack,
        TimerAction(period=3.0, actions=line_nodes + [spawner]),
    ])
