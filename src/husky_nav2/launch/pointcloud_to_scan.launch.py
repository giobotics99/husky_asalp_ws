"""Launch pointcloud_to_laserscan node for Husky A300.

Converts the 3D lidar pointcloud to a 2D laserscan on /scan,
with all TF topics remapped to the robot namespace.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace


def generate_launch_description():
    namespace = 'a300_00062'

    return LaunchDescription([
        DeclareLaunchArgument(
            'target_frame', default_value='base_link',
            description='Target frame for the laserscan'),
        DeclareLaunchArgument(
            'cloud_topic',
            default_value='sensors/lidar3d_0/pointcloud',
            description='Input pointcloud topic (relative to namespace). Raw cloud (~7 Hz): the Clearpath '
                        'nonground_filtered runs at ~1.5 Hz with ~2 s delay and starves AMCL; the floor is '
                        'removed here by min_height'),
        DeclareLaunchArgument(
            'scan_topic', default_value='/scan',
            description='Output laserscan topic'),

        GroupAction([
            PushRosNamespace(namespace),

            Node(
                package='pointcloud_to_laserscan',
                executable='pointcloud_to_laserscan_node',
                name='pointcloud_to_laserscan',
                remappings=[
                    ('cloud_in', LaunchConfiguration('cloud_topic')),
                    ('scan', LaunchConfiguration('scan_topic')),
                    ('/tf', f'/{namespace}/tf'),
                    ('/tf_static', f'/{namespace}/tf_static'),
                ],
                parameters=[{
                    'target_frame': LaunchConfiguration('target_frame'),
                    'transform_tolerance': 0.5,
                    'queue_size': 200,
                    'min_height': 0.10,
                    'max_height': 0.5,
                    'range_min': 0.8,
                    'range_max': 12.0,
                    'use_inf': True,
                }],
                output='screen',
            ),
        ]),
    ])
