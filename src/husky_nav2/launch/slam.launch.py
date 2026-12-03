"""Launch slam_toolbox for Husky A300.

Wraps slam_toolbox online_sync/async launch inside the robot namespace
with TF remapping to /a300_00062/tf and /a300_00062/tf_static.

Uses RewrittenYaml to inject the namespace as root_key so that
slam_toolbox (which runs as /a300_00062/slam_toolbox) can find its
parameters in the YAML file.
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
from launch_ros.actions import PushRosNamespace, SetRemap

from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    namespace = 'a300_00062'

    pkg_husky_nav2 = get_package_share_directory('husky_nav2')
    pkg_slam_toolbox = get_package_share_directory('slam_toolbox')

    scan_topic = LaunchConfiguration('scan_topic')

    # Rewrite the YAML with namespace as root key so that the
    # namespaced node /a300_00062/slam_toolbox can find its params.
    configured_params = RewrittenYaml(
        source_file=LaunchConfiguration('slam_params_file'),
        root_key=namespace,
        param_rewrites={
            'scan_topic': scan_topic,
            'map_name': f'/{namespace}/map',
            'autostart': LaunchConfiguration('autostart'),
        },
        convert_types=True,
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            choices=['true', 'false'],
            description='Use simulation time'),
        DeclareLaunchArgument(
            'sync', default_value='false',
            choices=['true', 'false'],
            description='Use synchronous SLAM'),
        DeclareLaunchArgument(
            'autostart', default_value='true',
            choices=['true', 'false'],
            description='Automatically startup slam_toolbox'),
        DeclareLaunchArgument(
            'use_lifecycle_manager', default_value='false',
            choices=['true', 'false'],
            description='Enable bond connection during node activation'),
        DeclareLaunchArgument(
            'scan_topic', default_value='/scan',
            description='2D laserscan topic'),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=PathJoinSubstitution([
                pkg_husky_nav2, 'config', 'slam.yaml']),
            description='Full path to the SLAM parameters file to use'),

        GroupAction([
            PushRosNamespace(namespace),

            SetRemap('/tf', f'/{namespace}/tf'),
            SetRemap('/tf_static', f'/{namespace}/tf_static'),
            SetRemap('/map', f'/{namespace}/map'),

            # Synchronous SLAM
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([
                        pkg_slam_toolbox, 'launch',
                        'online_sync_launch.py'])),
                launch_arguments=[
                    ('use_sim_time', LaunchConfiguration('use_sim_time')),
                    ('autostart', LaunchConfiguration('autostart')),
                    ('use_lifecycle_manager',
                     LaunchConfiguration('use_lifecycle_manager')),
                    ('slam_params_file', configured_params),
                ],
                condition=IfCondition(LaunchConfiguration('sync')),
            ),

            # Asynchronous SLAM
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([
                        pkg_slam_toolbox, 'launch',
                        'online_async_launch.py'])),
                launch_arguments=[
                    ('use_sim_time', LaunchConfiguration('use_sim_time')),
                    ('autostart', LaunchConfiguration('autostart')),
                    ('use_lifecycle_manager',
                     LaunchConfiguration('use_lifecycle_manager')),
                    ('slam_params_file', configured_params),
                ],
                condition=UnlessCondition(LaunchConfiguration('sync')),
            ),
        ]),
    ])
