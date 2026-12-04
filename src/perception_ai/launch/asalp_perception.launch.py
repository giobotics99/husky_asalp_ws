"""A-SALP perception node alone (camera already running through the Clearpath bringup).

    ros2 launch perception_ai asalp_perception.launch.py site_vocabulary:=/home/robot/asalp/vocab/site_vocabulary_lab.yaml
    ros2 launch perception_ai asalp_perception.launch.py mode:=closed model:=yolo26s-seg.pt
    ros2 launch perception_ai asalp_perception.launch.py site_vocabulary:=... memory_s:=8.0   # short-term memory
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('perception_ai'), 'config')
    ns = 'a300_00062'
    args = [
        DeclareLaunchArgument('mode', default_value='asalp', choices=['asalp', 'closed']),
        DeclareLaunchArgument('model', default_value='yoloe-26s-seg.pt',
                              description='.pt or TensorRT .engine (tools/export_engine.py)'),
        DeclareLaunchArgument('site_vocabulary', default_value='',
                              description='site_vocabulary_<site>.yaml exported by the viewer (mode asalp)'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(cfg, 'asalp_perception.yaml')),
        DeclareLaunchArgument('memory_s', default_value='0.0',
                              description='short-term memory of the static classes [s]; 0 = per-frame field'),
    ]
    node = Node(
        package='perception_ai', executable='asalp_perception_node', name='asalp_perception', output='screen',
        parameters=[LaunchConfiguration('params_file'), {
            'mode': LaunchConfiguration('mode'),
            'model': LaunchConfiguration('model'),
            'site_vocabulary': LaunchConfiguration('site_vocabulary'),
            'memory_s': ParameterValue(LaunchConfiguration('memory_s'), value_type=float),
            'nav_classes': os.path.join(cfg, 'nav_classes.yaml'),
            'closed_class_map': os.path.join(cfg, 'coco_to_nav.yaml'),
        }],
        remappings=[('/tf', f'/{ns}/tf'), ('/tf_static', f'/{ns}/tf_static')])
    return LaunchDescription(args + [node])
