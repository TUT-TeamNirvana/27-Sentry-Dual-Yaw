"""Four raw MJPEG USB camera publishers copied from the CUADC multirotor driver."""
import os
import sys
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def camera_nodes(context):
    config = LaunchConfiguration('config').perform(context)
    launch_dir = os.path.join(get_package_share_directory('rm_vision_bringup'), 'launch')
    if launch_dir not in sys.path:
        sys.path.insert(0, launch_dir)
    from aux_camera_config import camera_specs
    with open(config, encoding='utf-8') as stream:
        specs = camera_specs(yaml.safe_load(stream))
    return [Node(package='usb_cam', executable='usb_cam_node_exe', name='usb_camera',
                 namespace=s['namespace'], parameters=[s['parameters']], output='screen')
            for s in specs]


def generate_launch_description():
    config = os.path.join(get_package_share_directory('rm_vision_bringup'), 'config', 'multicamera.yaml')
    return LaunchDescription([DeclareLaunchArgument('config', default_value=config),
                              OpaqueFunction(function=camera_nodes)])
