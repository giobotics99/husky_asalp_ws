"""Launch AMCL localization for Husky A300.

Wraps nav2_bringup/localization_launch.py inside the robot namespace
with the local localization.yaml config.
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
            'map',
            default_value=PathJoinSubstitution([
                pkg_husky_nav2, 'maps', 'my_map2.yaml']),
            description='Full path to map yaml file to load'),
        DeclareLaunchArgument(
            'scan_topic', default_value='/scan',
            description='2D laserscan topic'),
        DeclareLaunchArgument(
            'autostart', default_value='true',
            choices=['true', 'false'],
            description='Automatically startup the nav2 stack'),

        GroupAction([
            PushRosNamespace(namespace),

            SetRemap('/tf', f'/{namespace}/tf'),
            SetRemap('/tf_static', f'/{namespace}/tf_static'),

            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([
                        pkg_nav2_bringup, 'launch',
                        'localization_launch.py'])),
                launch_arguments=[
                    ('namespace', namespace),
                    ('use_namespace', 'true'),
                    ('map', LaunchConfiguration('map')),
                    ('use_sim_time', LaunchConfiguration('use_sim_time')),
                    ('autostart', LaunchConfiguration('autostart')),
                    ('params_file', PathJoinSubstitution([
                        pkg_husky_nav2, 'config', 'localization.yaml'])),
                ],
            ),
        ]),
    ])
