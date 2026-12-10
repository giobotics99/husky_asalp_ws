"""Bringup: SLAM mapping session for Husky A300.

Launches everything needed to drive around and build a map:
  1. pointcloud_to_laserscan (3D lidar → /scan)
  2. odometry bridge (wheel odometry → Clearpath EKF → odom -> base_link): without it there is no odom frame and
     slam_toolbox publishes no map (2026-12-10: SLAM ran without odom/map until the bridge was started by hand)
  3. slam_toolbox (synchronous SLAM)

After mapping, save the map with:
  ros2 run nav2_map_server map_saver_cli -f ~/husky_nav2_ws/src/husky_nav2/maps/my_map \
      --ros-args -r __ns:=/a300_00062

Usage:
  ros2 launch husky_bringup slam_mapping.launch.py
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
from launch_ros.actions import Node


def generate_launch_description():
    pkg_husky_nav2 = get_package_share_directory('husky_nav2')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            choices=['true', 'false'],
            description='Use simulation time'),
        DeclareLaunchArgument(
            'sync', default_value='true',
            choices=['true', 'false'],
            description='Synchronous (true) or asynchronous (false) SLAM'),
        DeclareLaunchArgument(
            'odom_source', default_value='wheels', choices=['wheels', 'fixposition'],
            description='odometry fed to the Clearpath EKF: wheels indoors, fixposition with GNSS'),
        DeclareLaunchArgument(
            'autostart', default_value='true',
            choices=['true', 'false'],
            description='Automatically startup the nav2 stack'),    

        LogInfo(msg='=== Husky A300 — SLAM Mapping Session ==='),
        LogInfo(msg='Drive the robot around to build a map.'),
        LogInfo(msg='Save map: ros2 run nav2_map_server map_saver_cli '
                     '-f ~/husky_asalp_ws/src/husky_nav2/maps/my_map '
                     '--ros-args -r __ns:=/a300_00062'),

        # ── 1. Pointcloud → LaserScan ────────────────────────────
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    pkg_husky_nav2, 'launch',
                    'pointcloud_to_scan.launch.py'])),
        ),

        # ── 2. Odometry bridge (same as asalp_nav2.launch.py) ──
        Node(package='husky_nav2', executable='fixposition_remap_bridge.py', name='fixposition_remap_bridge',
             output='screen', parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time'),
                                           'source': LaunchConfiguration('odom_source')}]),

        # ── 3. SLAM Toolbox ─────────────────────────────────────
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    pkg_husky_nav2, 'launch',
                    'slam.launch.py'])),
            launch_arguments=[
                ('use_sim_time', LaunchConfiguration('use_sim_time')),
                ('sync', LaunchConfiguration('sync')),
                ('autostart', LaunchConfiguration('autostart')),
            ],
        ),
    ])
