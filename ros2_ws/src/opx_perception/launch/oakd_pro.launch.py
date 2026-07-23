"""Real-hardware camera pipeline: OAK-D Pro -> /opx/cloud + static camera TFs.

Wraps depthai_ros_driver_v3 (stereo depth) + depth_image_proc (depth -> cloud),
then cloud_relay renames the frame into our TF tree, exactly mirroring the SITL
pipeline so the planner/controller see no difference.

Adjust the base_link -> camera_link static TF to the real mount on the X500
(measured from the FMU/base_link origin to the OAK-D Pro left mono lens).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare


def launch_setup(context, *args, **kwargs):
    pkg_share = FindPackageShare('opx_perception').perform(context)
    depthai_prefix = get_package_share_directory('depthai_ros_driver_v3')
    camera_name = LaunchConfiguration('camera_name').perform(context)
    params_file = os.path.join(pkg_share, 'config', 'oak_d_pro_rgbd.yaml')

    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(depthai_prefix, 'launch', 'driver.launch.py')),
            launch_arguments={
                'name': camera_name,
                'params_file': params_file,
                'parent_frame': 'camera_link',
                'use_rviz': 'false',
            }.items(),
        ),
        LoadComposableNodes(
            target_container=camera_name + '_container',
            composable_node_descriptions=[
                ComposableNode(
                    package='depth_image_proc',
                    plugin='depth_image_proc::PointCloudXyzNode',
                    name='point_cloud_xyz',
                    remappings=[
                        ('image_rect', camera_name + '/stereo/image_raw'),
                        ('camera_info', camera_name + '/stereo/camera_info'),
                        ('points', camera_name + '/points'),
                    ],
                )
            ],
        ),
        Node(
            package='opx_perception', executable='cloud_relay',
            name='cloud_relay',
            parameters=[{'frame_id': 'camera_optical', 'stride': 2}],
            remappings=[('input', camera_name + '/points')],
            output='screen',
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('camera_name', default_value='oakd'),
        OpaqueFunction(function=launch_setup),
        # Mount of the OAK-D Pro on the real X500 — MEASURE AND UPDATE before flight.
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='tf_base_camera',
            arguments=['--x', '0.10', '--y', '0.0', '--z', '0.05',
                       '--frame-id', 'base_link', '--child-frame-id', 'camera_link'],
        ),
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='tf_camera_optical',
            arguments=['--roll', '-1.5707963', '--pitch', '0', '--yaw', '-1.5707963',
                       '--frame-id', 'camera_link', '--child-frame-id', 'camera_optical'],
        ),
    ])
