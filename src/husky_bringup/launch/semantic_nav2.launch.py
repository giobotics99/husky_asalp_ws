"""Bringup: Semantic Nav2 for Husky A300.

Launches the full semantic-aware autonomous navigation stack:
  1. pointcloud_to_laserscan (3D lidar → /scan)
  2. AMCL localization (with map)
  3. Perception: Oak-D camera + YOLO segmentation → SemanticGrid
  4. Nav2 navigation stack with DWB + SemanticCritic

Usage:
  # With default map and params:
  ros2 launch husky_bringup semantic_nav2.launch.py

  # With your own map:
  ros2 launch husky_bringup semantic_nav2.launch.py \
      map:=/path/to/your_map.yaml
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
        # ── Arguments ─────────────────────────────────────────────
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            choices=['true', 'false'],
            description='Use simulation time'),
        DeclareLaunchArgument(
            'map',
            default_value=PathJoinSubstitution([
                pkg_husky_nav2, 'maps', 'my_map2.yaml']),
            description='Full path to map YAML file'),
        DeclareLaunchArgument(
            'autostart', default_value='true',
            choices=['true', 'false'],
            description='Automatically startup the nav2 stack'),
        DeclareLaunchArgument(
            'nav2_params_file',
            default_value=PathJoinSubstitution([
                pkg_husky_nav2, 'config', 'nav2_DWB_semantic.yaml']),
            description='Nav2 parameters file (includes SemanticCritic)'),
        DeclareLaunchArgument(
            'image_topic',
            default_value='/a300_00062/oak_d_pro_w_front/image_color/compressed',
            description='RGB image topic from the front camera'),
        DeclareLaunchArgument(
            'pointcloud_topic',
            default_value='/a300_00062/sensors/camera_0/pointcloud',
            description='Pointcloud topic from the front camera'),
        DeclareLaunchArgument(
            'robot_frame', default_value='base_link',
            description='Robot base frame for perception'),
        DeclareLaunchArgument(
            'sensor_frame',
            default_value='camera_0_link',
            description='Optical frame of the front camera'),

        LogInfo(msg='=== Husky A300 — Semantic Nav2 (AMCL + DWB + CustomCritic) ==='),

        # ── 1. Pointcloud → LaserScan ────────────────────────────
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    pkg_husky_nav2, 'launch',
                    'pointcloud_to_scan.launch.py'])),
        ),

        # ── 2. AMCL Localization ────────────────────────────────
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    pkg_husky_nav2, 'launch',
                    'localization.launch.py'])),
            launch_arguments=[
                ('use_sim_time', LaunchConfiguration('use_sim_time')),
                ('map', LaunchConfiguration('map')),
                ('autostart', LaunchConfiguration('autostart')),
            ],
        ),

        # ── 3. YOLO Segmentation (camera already running on robot) ──
        Node(
            package='perception_ai',
            executable='segmentation_node',
            name='yolo_segmentation_node',
            output='screen',
            parameters=[{
                'image_topic': LaunchConfiguration('image_topic'),
                'pointcloud_topic': LaunchConfiguration('pointcloud_topic'),
                'robot_frame': LaunchConfiguration('robot_frame'),
                'sensor_frame': LaunchConfiguration('sensor_frame'),
                'confidence_threshold': 0.3,
            }],
            remappings=[
                ('/tf', '/a300_00062/tf'),
                ('/tf_static', '/a300_00062/tf_static')
            ]
        ),

        # ── 4. Nav2 Stack (DWB + SemanticCritic) ────────────────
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
