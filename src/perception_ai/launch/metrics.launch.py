import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # Paths
    # pkg_dir = get_package_share_directory('perception_ai')

    # Arguments
    run_name_arg = DeclareLaunchArgument(
        'run_name',
        default_value='dwb_run',
        description='Name of the experiment run'
    )
    log_dir_arg = DeclareLaunchArgument(
        'log_dir',
        default_value='/tmp/',
        description='Directory to save CSV logs'
    )
    namespace_arg = DeclareLaunchArgument(
        'namespace',
        default_value='a300_00062',
        description='Robot namespace'
    )
    odom_topic_arg = DeclareLaunchArgument(
        'odom_topic',
        default_value='platform/odom',
        description='Odometry topic to subscribe to'
    )

    # Metrics Logger Node
    metrics_logger_node = Node(
        package='perception_ai',
        executable='metrics_logger',
        name='metrics_logger_node',
        namespace=LaunchConfiguration('namespace'),
        output='screen',
        parameters=[{
            'run_name': LaunchConfiguration('run_name'),
            'log_dir': LaunchConfiguration('log_dir'),
            'odom_topic': LaunchConfiguration('odom_topic'),
        }]
    )

    return LaunchDescription([
        run_name_arg,
        log_dir_arg,
        namespace_arg,
        odom_topic_arg,
        metrics_logger_node
    ])
