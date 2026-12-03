"""All-in-one navigation launch for Husky A300.

Launches:
  1. pointcloud_to_laserscan (3D lidar -> /scan)
  2. Localization (AMCL) OR SLAM (slam_toolbox), selected via use_slam arg
  3. Nav2 navigation stack

Usage:
  # SLAM mode (mapping):
  ros2 launch husky_nav2 navigation.launch.py use_slam:=true

  # Localization mode (existing map):
  ros2 launch husky_nav2 navigation.launch.py use_slam:=false map:=/path/to/map.yaml
"""

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import PushRosNamespace


def generate_launch_description():
    namespace = 'a300_00062'
    pkg_husky_nav2 = get_package_share_directory('husky_nav2')

    use_slam = LaunchConfiguration('use_slam')
    use_sim_time = LaunchConfiguration('use_sim_time')
    scan_topic = LaunchConfiguration('scan_topic')

    return LaunchDescription([
        # ── Arguments ─────────────────────────────────────────────
        DeclareLaunchArgument(
            'use_slam', default_value='false',
            choices=['true', 'false'],
            description='Use SLAM instead of localization'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            choices=['true', 'false'],
            description='Use simulation time'),
        DeclareLaunchArgument(
            'scan_topic', default_value='/scan',
            description='2D laserscan topic'),
        DeclareLaunchArgument(
            'map',
            default_value=PathJoinSubstitution([
                pkg_husky_nav2, 'maps', 'warehouse.yaml']),
            description='Map YAML file (used only when use_slam:=false)'),
        DeclareLaunchArgument(
            'sync', default_value='true',
            choices=['true', 'false'],
            description='Synchronous SLAM (used only when use_slam:=true)'),
        DeclareLaunchArgument(
            'autostart', default_value='true',
            choices=['true', 'false'],
            description='Automatically startup the nav2 stack'),
        DeclareLaunchArgument(
            'nav2_params_file',
            default_value=PathJoinSubstitution([
                pkg_husky_nav2, 'config', 'nav2_DWB.yaml']),
            description='Full path to the Nav2 parameters file to use'),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=PathJoinSubstitution([
                pkg_husky_nav2, 'config', 'slam.yaml']),
            description='Full path to the SLAM parameters file to use'),

        # ── 1. Pointcloud → LaserScan ────────────────────────────
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    pkg_husky_nav2, 'launch',
                    'pointcloud_to_scan.launch.py'])),
            launch_arguments=[
                ('scan_topic', scan_topic),
            ],
        ),

        # ── 2a. Localization (AMCL) — when NOT using SLAM ───────
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    pkg_husky_nav2, 'launch',
                    'localization.launch.py'])),
            launch_arguments=[
                ('use_sim_time', use_sim_time),
                ('map', LaunchConfiguration('map')),
                ('scan_topic', scan_topic),
                ('autostart', LaunchConfiguration('autostart')),
            ],
            condition=UnlessCondition(use_slam),
        ),

        # ── 2b. SLAM — when using SLAM ──────────────────────────
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    pkg_husky_nav2, 'launch',
                    'slam.launch.py'])),
            launch_arguments=[
                ('use_sim_time', use_sim_time),
                ('sync', LaunchConfiguration('sync')),
                ('scan_topic', scan_topic),
                ('slam_params_file', LaunchConfiguration('slam_params_file')),
            ],
            condition=IfCondition(use_slam),
        ),

        # ── 3. Nav2 Stack ────────────────────────────────────────
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    pkg_husky_nav2, 'launch',
                    'nav2.launch.py'])),
            launch_arguments=[
                ('use_sim_time', use_sim_time),
                ('autostart', LaunchConfiguration('autostart')),
                ('params_file', LaunchConfiguration('nav2_params_file')),
            ],
        ),
    ])
