"""SITL camera pipeline: gz depth camera -> /opx/cloud + static camera TFs.

The x500_depth model carries an OakD-Lite whose gz depth sensor publishes
`/depth_camera/points`. We bridge it, then cloud_relay stamps our TF frame name.

Frame chain published here:
  base_link -> camera_link          (mount: 0.13 0 0.26, forward)
  camera_link -> camera_optical     (REP-103 optical rotation)

`cloud_frame` selects which frame the cloud is stamped with. **Gazebo Harmonic's
depth-camera point clouds are in the FLU sensor convention (x forward, y left,
z up)** — verified empirically: with the drone parked, all points sit at
z = -0.25 (ground below the camera) with x = forward range. Stamping them
`camera_optical` (the wrong assumption this stack originally shipped with)
rotates the whole world 90 deg twice and fills the map with phantom geometry.
The real OAK-D (hardware launch) DOES use optical convention — that pipeline
keeps `camera_optical`.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cloud_frame = LaunchConfiguration('cloud_frame')

    return LaunchDescription([
        DeclareLaunchArgument('cloud_frame', default_value='camera_link'),

        # /clock + RGB camera image — small/medium messages, bridge handles them.
        Node(
            package='ros_gz_bridge', executable='parameter_bridge',
            name='gz_clock_bridge',
            arguments=[
                '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                '/camera@sensor_msgs/msg/Image[gz.msgs.Image',
            ],
            output='screen',
        ),
        # Heavy pointcloud comes via native gz-transport, decimated BEFORE the
        # ROS hop — ros_gz_bridge's ~5 MB clouds don't survive DDS/UDP reliably.
        Node(
            package='opx_perception', executable='gz_cloud_source',
            name='gz_cloud_source',
            parameters=[{'gz_topic': '/depth_camera/points',
                         'frame_id': cloud_frame,
                         'stride': 4,
                         'use_sim_time': True}],
            output='screen',
        ),
        # OakD-Lite mount on x500_depth: base (.12 .03 .242) + sensor (.012 -.03 .019)
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='tf_base_camera',
            arguments=['--x', '0.13', '--y', '0.0', '--z', '0.26',
                       '--frame-id', 'base_link', '--child-frame-id', 'camera_link'],
        ),
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='tf_camera_optical',
            arguments=['--roll', '-1.5707963', '--pitch', '0', '--yaw', '-1.5707963',
                       '--frame-id', 'camera_link', '--child-frame-id', 'camera_optical'],
        ),
    ])
