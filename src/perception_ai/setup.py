import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'perception_ai'

def get_data_files():
    data_files = [
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py') + glob('launch/*_launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/tools', glob('tools/*')),
    ]
            
    return data_files

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=get_data_files(),
    install_requires=['setuptools'],   # Python packages come from the asalp venv (see README), not from colcon
    zip_safe=True,
    maintainer='giovanna',
    maintainer_email='gio.guaragnella@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',

    entry_points={
        'console_scripts': [
            'segmentation_node = perception_ai.segmentation_node:main',
            'asalp_perception_node = perception_ai.asalp_perception_node:main',
            'metrics_logger = perception_ai.metrics_logger:main',
            'metrics_analyzer = perception_ai.metrics_analyzer:main'
        ],
    },
)
