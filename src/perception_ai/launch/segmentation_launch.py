from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg_share = get_package_share_directory('perception_ai')
    
    # Path to default config in the FreeSOLO repo inside the package
    # Note: FreeSOLO is expected to be in the src/perception_ai/FreeSOLO dir
    # which is not typically installed in share. 
    # Let's assume the user runs from workspace or we point to the src path.
    # For a proper ROS2 package, FreeSOLO should be installed.
    # Here we use a relative path for simplicity in this setup.
    
    return LaunchDescription([
        Node(
            package='perception_ai',
            executable='segmentation_node',
            name='yolo_segmentation_node',
            output='screen',
            parameters=[{
                'model_name': 'yolo11n-seg.pt',
                'confidence_threshold': 0.25,
                'grid_resolution': 0.05,
                'grid_width': 100,
                'grid_height': 100
            }],
            remappings=[
                ('/tf', '/a300_00062/tf'),
                ('/tf_static', '/a300_00062/tf_static')
            ]
        )
    ])