"""Hardware stack for the Jetson on the X500.

Starts: MicroXRCEAgent (serial to Pixhawk) -> OAK-D Pro pipeline -> planner ->
        mission controller. No RViz on the drone; visualize from a ground station
        over the network (`ROS_DOMAIN_ID` must match).

  ros2 launch opx_bringup hardware.launch.py mission:=/abs/path/mission.yaml

PX4 side (set once via QGC): UXRCE_DDS_CFG=TELEM2, SER_TEL2_BAUD=921600,
COM_OBL_RC_ACT=Hold. Pilot arms and switches to OFFBOARD manually (auto_arm=false).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup = get_package_share_directory('opx_bringup')
    perception = get_package_share_directory('opx_perception')
    params = os.path.join(bringup, 'config', 'stack_hardware.yaml')

    mission = LaunchConfiguration('mission')
    fcu_dev = LaunchConfiguration('fcu_dev')
    fcu_baud = LaunchConfiguration('fcu_baud')

    return LaunchDescription([
        DeclareLaunchArgument('mission'),
        DeclareLaunchArgument('fcu_dev', default_value='/dev/ttyTHS1'),
        DeclareLaunchArgument('fcu_baud', default_value='921600'),

        ExecuteProcess(
            cmd=['MicroXRCEAgent', 'serial', '--dev', fcu_dev, '-b', fcu_baud],
            output='screen'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(perception, 'launch', 'oakd_pro.launch.py'))),

        Node(package='opx_planner', executable='planner_node',
             name='opx_planner', parameters=[params], output='screen'),

        Node(package='opx_control', executable='mission_node',
             name='opx_mission',
             parameters=[params, {'mission_file': mission}],
             output='screen'),
    ])
