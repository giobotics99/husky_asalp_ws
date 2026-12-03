"""Bringup: Nav2 with localization (AMCL) for Husky A300.

Launches the full autonomous navigation stack with an existing map:
  1. pointcloud_to_laserscan (3D lidar → /scan)
  2. AMCL localization (with map)
  3. Nav2 navigation stack
"""

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import PushRosNamespace, SetRemap
from launch_ros.actions import Node, PushRosNamespace, SetRemap


def generate_launch_description():
    pkg_husky_nav2 = get_package_share_directory('husky_nav2')

    # Argomenti di Launch
    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml = LaunchConfiguration('map')
    autostart = LaunchConfiguration('autostart')
    nav2_params_file = LaunchConfiguration('nav2_params_file')
    robot_namespace = LaunchConfiguration('namespace')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            choices=['true', 'false'],
            description='Use simulation time'),
        DeclareLaunchArgument(
            'namespace', default_value='a300_00062',
            description='Robot namespace (Clearpath Husky A300)'),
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
                pkg_husky_nav2, 'config', 'nav2_DWB.yaml']),
            description='Full path to the Nav2 parameters file to use'),

        LogInfo(msg='=== Husky A300 — Nav2 with Localization ==='),

        # GroupAction: Applica il namespace Clearpath e forza il remapping TF per TUTTI i nodi sottostanti
        GroupAction([
            # PushRosNamespace(robot_namespace),

            # Remapping Globale TF: forza i listener Nav2/AMCL a leggere da /a300_00062/tf
            SetRemap(src='/tf', dst=['/', robot_namespace, '/tf']),
            SetRemap(src='/tf_static', dst=['/', robot_namespace, '/tf_static']),

            # ── 1. Pointcloud → LaserScan ────────────────────────────
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([
                        pkg_husky_nav2, 'launch',
                        'pointcloud_to_scan.launch.py'])),
            ),

            # ── 2. Fixposition Remap Bridge ──────────────────────────
            Node(
                package='husky_nav2',
                executable='fixposition_remap_bridge.py',
                name='fixposition_remap_bridge',
                output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time,
                }],
            ),

            # ── 3. AMCL Localization ────────────────────────────────
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([
                        pkg_husky_nav2, 'launch',
                        'localization.launch.py'])),
                launch_arguments=[
                    ('use_sim_time', use_sim_time),
                    ('map', map_yaml),
                    ('autostart', autostart),
                    ('use_namespace', 'false'), # Evita doppi namespace in nav2
                ],
            ),

            # ── 4. Nav2 Stack ────────────────────────────────────────
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([
                        pkg_husky_nav2, 'launch',
                        'nav2.launch.py'])),
                launch_arguments=[
                    ('use_sim_time', use_sim_time),
                    ('autostart', autostart),
                    ('params_file', nav2_params_file),
                    ('use_namespace', 'false'), # Evita doppi namespace in nav2
                ],
            ),
        ])
    ])