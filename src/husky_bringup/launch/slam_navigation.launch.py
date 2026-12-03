"""Bringup: SLAM navigation for Husky A300 (no pre-built map needed).

Launches autonomous navigation with simultaneous mapping:
  1. pointcloud_to_laserscan (3D lidar → /scan)
  2. slam_toolbox (builds the map while navigating)
  3. Nav2 navigation stack

Usage:
  ros2 launch husky_bringup slam_navigation.launch.py
"""

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution


def generate_launch_description():
    pkg_husky_nav2 = get_package_share_directory('husky_nav2')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            choices=['true', 'false'],
            description='Use simulation time'),
        DeclareLaunchArgument(
            'sync', default_value='false',
            choices=['true', 'false'],
            description='Synchronous (true) or asynchronous (false) SLAM'),
        DeclareLaunchArgument(
            'autostart', default_value='true',
            choices=['true', 'false'],
            description='Automatically startup the nav2 stack'),
        DeclareLaunchArgument(
            'nav2_params_file',
            default_value=PathJoinSubstitution([
                pkg_husky_nav2, 'config', 'nav2_DWB_slam.yaml']),
            description='Full path to the Nav2 parameters file to use'),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=PathJoinSubstitution([
                pkg_husky_nav2, 'config', 'slam_nav2.yaml']),
            description='Full path to the SLAM parameters file to use'),

        LogInfo(msg='=== Husky A300 — SLAM Navigation (no map) ==='),

        # ── 1. Pointcloud → LaserScan ────────────────────────────
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    pkg_husky_nav2, 'launch',
                    'pointcloud_to_scan.launch.py'])),
        ),

        # ── 2. SLAM Toolbox ─────────────────────────────────────
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    pkg_husky_nav2, 'launch',
                    'slam.launch.py'])),
            launch_arguments=[
                ('use_sim_time', LaunchConfiguration('use_sim_time')),
                ('sync', LaunchConfiguration('sync')),
                ('autostart', LaunchConfiguration('autostart')),
                ('slam_params_file', LaunchConfiguration('slam_params_file')),
            ],
        ),

        # ── 3. Nav2 Stack ────────────────────────────────────────
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    pkg_husky_nav2, 'launch',
                    'nav2.launch.py'])),
            launch_arguments=[  
                ('use_sim_time', LaunchConfiguration('use_sim_time')),
                ('autostart', LaunchConfiguration('autostart')),
                ('params_file', LaunchConfiguration('nav2_params_file')),
            ],
        ),
    ])
