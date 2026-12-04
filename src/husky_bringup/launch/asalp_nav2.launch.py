"""Bringup: A-SALP on the Husky A300 (the three configurations of Table 3).

Same infrastructure as semantic_nav2.launch.py (LiDAR -> scan, AMCL on the SLAM map, Nav2 in the a300_00062
namespace); the perception is the A-SALP node and the DWB parameters are those of the paper.

  # A-SALP (site vocabulary from the viewer)
  ros2 launch husky_bringup asalp_nav2.launch.py perception:=asalp \
      site_vocabulary:=/home/robot/asalp/vocab/site_vocabulary_lab.yaml map:=/path/map.yaml
  # same, with the short-term memory of the semantic field (static classes persist 8 s; ablation of Table 3)
  ros2 launch husky_bringup asalp_nav2.launch.py perception:=asalp memory_s:=8.0 \
      site_vocabulary:=/home/robot/asalp/vocab/site_vocabulary_lab.yaml map:=/path/map.yaml
  # closed-set baseline (semantic critic fed by YOLO26s-seg with COCO labels)
  ros2 launch husky_bringup asalp_nav2.launch.py perception:=closed model:=yolo26s-seg.pt map:=/path/map.yaml
  # geometric planner (DWB without semantic critic)
  ros2 launch husky_bringup asalp_nav2.launch.py perception:=none map:=/path/map.yaml

Before launching: on the robot `docker stop app-onav-autonomy-1` (see README).
"""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    nav = get_package_share_directory('husky_nav2')
    per = get_package_share_directory('perception_ai')
    perception = LaunchConfiguration('perception')
    nav2_params = PythonExpression([
        "'", PathJoinSubstitution([nav, 'config', 'nav2_DWB_geometric.yaml']), "' if '", perception,
        "' == 'none' else '", PathJoinSubstitution([nav, 'config', 'nav2_DWB_asalp.yaml']), "'"])
    lifecycle_up = TimerAction(period=5.0, actions=[Node(
        package='husky_nav2', executable='nav2_lifecycle_up.py', name='nav2_lifecycle_up', output='screen')],
        condition=UnlessCondition(LaunchConfiguration('autostart')))
    return LaunchDescription([
        DeclareLaunchArgument('perception', default_value='asalp', choices=['asalp', 'closed', 'none']),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('map', default_value=PathJoinSubstitution([nav, 'maps', 'my_map2.yaml'])),
        # autostart false: on the A300 the first lifecycle response of a node is often lost and
        # nav2_lifecycle_manager waits forever; nav2_lifecycle_up.py does the bringup with retries instead
        DeclareLaunchArgument('autostart', default_value='false'),
        DeclareLaunchArgument('model', default_value='yoloe-26s-seg.pt'),
        DeclareLaunchArgument('site_vocabulary', default_value=''),
        DeclareLaunchArgument('memory_s', default_value='0.0',
                              description='short-term memory of the semantic field [s]; 0 = per-frame (paper)'),
        DeclareLaunchArgument('odom_source', default_value='wheels', choices=['wheels', 'fixposition'],
                              description='odometry fed to the Clearpath EKF: wheels indoors, fixposition with GNSS'),
        LogInfo(msg=['=== Husky A300 - A-SALP, perception: ', perception, ' ===']),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            PathJoinSubstitution([nav, 'launch', 'pointcloud_to_scan.launch.py']))),
        # the Clearpath EKF fuses sensors/ins_0/xvn/odometry_enu_nav2 (odom -> base_link): without this bridge there
        # is no odom frame and AMCL drops every scan. Indoors the Fixposition is not initialised: wheels by default
        Node(package='husky_nav2', executable='fixposition_remap_bridge.py', name='fixposition_remap_bridge',
             output='screen', parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time'),
                                           'source': LaunchConfiguration('odom_source')}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([nav, 'launch', 'localization.launch.py'])),
            launch_arguments=[('use_sim_time', LaunchConfiguration('use_sim_time')),
                              ('map', LaunchConfiguration('map')),
                              ('autostart', LaunchConfiguration('autostart'))]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([per, 'launch', 'asalp_perception.launch.py'])),
            launch_arguments=[('mode', perception), ('model', LaunchConfiguration('model')),
                              ('site_vocabulary', LaunchConfiguration('site_vocabulary')),
                              ('memory_s', LaunchConfiguration('memory_s'))],
            condition=IfCondition(PythonExpression(["'", perception, "' != 'none'"]))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([nav, 'launch', 'nav2.launch.py'])),
            launch_arguments=[('use_sim_time', LaunchConfiguration('use_sim_time')),
                              ('autostart', LaunchConfiguration('autostart')),
                              ('params_file', nav2_params)]),
        lifecycle_up,
    ])
