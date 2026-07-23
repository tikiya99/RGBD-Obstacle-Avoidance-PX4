"""Full SITL stack (PX4 SITL itself is started separately by scripts/run_sitl.sh).

Starts: MicroXRCEAgent (UDP :8888) -> gz camera bridge + cloud relay + camera TFs
        -> opx_planner -> opx_control mission node -> RViz (optional).

  ros2 launch opx_bringup sitl.launch.py mission:=/abs/path/to/mission.yaml
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup = get_package_share_directory('opx_bringup')
    perception = get_package_share_directory('opx_perception')
    params = os.path.join(bringup, 'config', 'stack_sitl.yaml')

    mission = LaunchConfiguration('mission')
    use_rviz = LaunchConfiguration('rviz')

    return LaunchDescription([
        DeclareLaunchArgument('mission'),
        DeclareLaunchArgument('rviz', default_value='true'),

        # keep gz-transport off docker0 — must match run_sitl.sh
        SetEnvironmentVariable('GZ_IP', '127.0.0.1'),

        # PX4 <-> ROS 2 bridge
        ExecuteProcess(cmd=['MicroXRCEAgent', 'udp4', '-p', '8888'], output='screen'),

        # camera pipeline (gz bridge + relay + static TFs)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(perception, 'launch', 'sitl_camera.launch.py'))),

        # Everything runs on gz sim time (lockstep: PX4 time == sim time), so
        # cloud stamps, TF and offboard timestamps all share one clock.
        Node(package='opx_planner', executable='planner_node',
             name='opx_planner',
             parameters=[params, {'use_sim_time': True}], output='screen'),

        Node(package='opx_control', executable='mission_node',
             name='opx_mission',
             parameters=[params, {'mission_file': mission, 'use_sim_time': True}],
             output='screen'),

        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', os.path.join(bringup, 'rviz', 'opx.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(use_rviz), output='screen'),
    ])
