"""Hardware stack for the Jetson on the X500.

Starts: OAK-D Pro pipeline -> planner -> mission controller. MicroXRCEAgent is
        NOT started here -- it runs as a persistent systemd service
        (microxrce-agent.service, udp4 -p 8888) over the baseboard's internal
        Ethernet switch (see WALKTHROUGH.md section 6 / 2026-07-27 log entry).
        No RViz on the drone; visualize from a ground station over the network
        (`ROS_DOMAIN_ID` must match).

  ros2 launch opx_bringup hardware.launch.py mission:=/abs/path/mission.yaml

PX4 side (set once via QGC): UXRCE_DDS_CFG=1000 (Ethernet), UXRCE_DDS_PRT=8888,
UXRCE_DDS_AG_IP=-1062731775 (signed int32 for the Jetson's 192.168.0.1),
MAV_2_CONFIG=0, COM_OBL_RC_ACT=Hold. Pilot arms and switches to OFFBOARD
manually (auto_arm=false).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup = get_package_share_directory('opx_bringup')
    perception = get_package_share_directory('opx_perception')
    params = os.path.join(bringup, 'config', 'stack_hardware.yaml')

    mission = LaunchConfiguration('mission')

    return LaunchDescription([
        DeclareLaunchArgument('mission'),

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
