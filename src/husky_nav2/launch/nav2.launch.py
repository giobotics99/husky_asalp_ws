"""Launch Nav2 stack for Husky A300.

Wraps nav2_bringup/navigation_launch.py inside the robot namespace
with the odom remap (odom -> platform/odom) and TF remapping.
"""

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import PushRosNamespace, SetRemap


def generate_launch_description():
    namespace = 'a300_00062'

    pkg_husky_nav2 = get_package_share_directory('husky_nav2')
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            choices=['true', 'false'],
            description='Use simulation time'),
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution([
                pkg_husky_nav2, 'config', 'nav2_DWB.yaml']),
            description='Full path to the ROS2 parameters file to use for all launched nodes'),
        DeclareLaunchArgument(
            'autostart', default_value='true',
            choices=['true', 'false'],
            description='Automatically startup the nav2 stack'),

        GroupAction([
            PushRosNamespace(namespace),

            # Global TF remapping
            SetRemap('/tf', f'/{namespace}/tf'),
            SetRemap('/tf_static', f'/{namespace}/tf_static'),

            # Remap the odom topic to the platform's filtered odometry
            SetRemap('/' + namespace + '/odom', '/' + namespace + '/platform/odom'),

            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([
                        pkg_nav2_bringup, 'launch',
                        'navigation_launch.py'])),
                launch_arguments=[
                    ('use_sim_time', LaunchConfiguration('use_sim_time')),
                    ('use_namespace', 'true'),
                    ('params_file', LaunchConfiguration('params_file')),
                    ('use_composition', 'False'),
                    ('autostart', LaunchConfiguration('autostart')),
                    ('namespace', namespace),
                ],
            ),
        ]),
    ])
