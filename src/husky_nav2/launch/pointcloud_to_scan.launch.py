"""LaserScan on /scan for Husky A300: front 3D lidar + rear OAK-D (camera_1), merged.

  sensors/lidar3d_0/pointcloud  -> pointcloud_to_laserscan -> /scan_front   (Robin W, ~120 deg in front)
  sensors/camera_1/pointcloud   -> pointcloud_to_laserscan -> /scan_rear    (rear OAK-D, depth only)
  /scan_front + /scan_rear      -> scan_merger.py          -> /scan         (beam-wise minimum)

Both scans are 360 deg in base_link with the same angular grid, so the merge is a per-beam min.
rear:=false -> the lidar scan goes straight to /scan (previous behaviour).
The semantic perception (A-SALP) still uses only the front camera: this is geometry only.
TF topics are remapped to the robot namespace.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace

NS = 'a300_00062'
TF_REMAP = [('/tf', f'/{NS}/tf'), ('/tf_static', f'/{NS}/tf_static')]

# same 360 deg grid for front and rear (required by the merger)
GRID = {
    'angle_min': -3.14159265,
    'angle_max': 3.14159265,
    'angle_increment': 0.00872665,   # 0.5 deg
    'scan_time': 0.1,
    'use_inf': True,
    'transform_tolerance': 0.5,
    'queue_size': 200,
    # floor at about -0.136 m in base_link: 0.10..0.5 = 0.24..0.64 m above the floor
    'min_height': 0.10,
    'max_height': 0.5,
}


def generate_launch_description():
    target_frame = LaunchConfiguration('target_frame')
    rear = LaunchConfiguration('rear')

    def p2l(name, cloud, scan, extra, condition=None):
        return Node(
            package='pointcloud_to_laserscan',
            executable='pointcloud_to_laserscan_node',
            name=name,
            remappings=[('cloud_in', cloud), ('scan', scan)] + TF_REMAP,
            parameters=[{**GRID, 'target_frame': target_frame, **extra}],
            condition=condition,
            output='screen',
        )

    return LaunchDescription([
        DeclareLaunchArgument('target_frame', default_value='base_link'),
        DeclareLaunchArgument(
            'cloud_topic', default_value='sensors/lidar3d_0/pointcloud',
            description='Front lidar cloud (relative to namespace). Raw cloud (~7 Hz): the Clearpath '
                        'nonground_filtered runs at ~1.5 Hz with ~2 s delay and starves AMCL'),
        DeclareLaunchArgument(
            'rear_cloud_topic', default_value='sensors/camera_1/pointcloud',
            description='Rear OAK-D cloud (relative to namespace)'),
        DeclareLaunchArgument('scan_topic', default_value='/scan', description='Output (merged) laserscan'),
        DeclareLaunchArgument('rear', default_value='true', choices=['true', 'false'],
                              description='Add the rear camera to /scan'),
        DeclareLaunchArgument('rear_range_min', default_value='0.6',
                              description='Rear: ignore points closer than this to base_link (robot body)'),
        DeclareLaunchArgument('rear_range_max', default_value='2.5',
                              description='Rear: stereo depth and a small pitch error turn the far floor into '
                                          'fake obstacles (2.5 = local costmap obstacle range)'),
        DeclareLaunchArgument('rear_min_height', default_value='0.15',
                              description='Rear: lowest point kept, in base_link (floor ~ -0.136)'),

        GroupAction([
            PushRosNamespace(NS),
            # front lidar: straight to /scan without the rear camera, otherwise to /scan_front
            p2l('pointcloud_to_laserscan', LaunchConfiguration('cloud_topic'), LaunchConfiguration('scan_topic'),
                {'range_min': 0.8, 'range_max': 12.0}, UnlessCondition(rear)),
            p2l('pointcloud_to_laserscan', LaunchConfiguration('cloud_topic'), '/scan_front',
                {'range_min': 0.8, 'range_max': 12.0}, IfCondition(rear)),
            p2l('pointcloud_to_laserscan_rear', LaunchConfiguration('rear_cloud_topic'), '/scan_rear',
                {'range_min': LaunchConfiguration('rear_range_min'),
                 'range_max': LaunchConfiguration('rear_range_max'),
                 'min_height': LaunchConfiguration('rear_min_height')}, IfCondition(rear)),
            Node(
                package='husky_nav2',
                executable='scan_merger.py',
                name='scan_merger',
                parameters=[{'front_topic': '/scan_front', 'rear_topic': '/scan_rear',
                             'out_topic': LaunchConfiguration('scan_topic'), 'max_age': 0.5}],
                condition=IfCondition(rear),
                output='screen',
            ),
        ]),
    ])
