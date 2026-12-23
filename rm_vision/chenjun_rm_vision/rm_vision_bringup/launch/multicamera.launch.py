"""Opt-in five-camera path. Uses only vision_serial_v2; original serial node is excluded."""
import os
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, EmitEvent
from launch.conditions import IfCondition
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node, ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue


def create_nodes(context):
    share = get_package_share_directory('rm_vision_bringup')
    baseline = os.path.join(share, 'config', 'node_params.yaml')
    config = LaunchConfiguration('config').perform(context)
    hardware = LaunchConfiguration('hardware')
    camera = LaunchConfiguration('camera').perform(context)
    if camera not in ('hik', 'mv'):
        raise ValueError('camera must be hik or mv')
    model = os.path.join(get_package_share_directory('rm_gimbal_description'),
                         'urdf', 'rm_gimbal.urdf.xacro')
    # Fixed camera extrinsics default to upstream launch_params; explicitly override after calibration.
    import yaml
    with open(os.path.join(share, 'config', 'launch_params.yaml')) as stream:
        original = yaml.safe_load(stream)
    description = Command(['xacro ', model, ' xyz:=', original['odom2camera']['xyz'],
                           ' rpy:=', original['odom2camera']['rpy']])
    result = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(description, value_type=str)}]),
        Node(package='rm_vision_manager', executable='manager', name='rm_vision_manager',
             parameters=[config], output='screen', on_exit=EmitEvent(event=Shutdown(reason='manager exited'))),
        Node(package='rm_vision_manager', executable='serial_v2', name='vision_serial_v2',
             parameters=[config, {'simulate': ParameterValue(LaunchConfiguration('simulate_serial'), value_type=bool)}],
             output='screen', on_exit=EmitEvent(event=Shutdown(reason='serial outlet exited'))),
        Node(package='armor_tracker', executable='armor_tracker_node', name='armor_tracker',
             parameters=[baseline, config], output='screen'),
    ]
    package, plugin = (('hik_camera', 'hik_camera::HikCameraNode') if camera == 'hik' else
                       ('mindvision_camera', 'mindvision_camera::MVCameraNode'))
    result.append(ComposableNodeContainer(
        name='main_camera_detector', namespace='', package='rclcpp_components',
        executable='component_container', condition=IfCondition(hardware),
        composable_node_descriptions=[
            ComposableNode(package=package, plugin=plugin, name='camera_node', parameters=[baseline]),
            ComposableNode(package='armor_detector', plugin='rm_auto_aim::ArmorDetectorNode',
                           name='armor_detector', parameters=[baseline])], output='screen'))
    launch_dir = os.path.join(share, 'launch')
    if launch_dir not in sys.path:
        sys.path.insert(0, launch_dir)
    from aux_camera_config import camera_specs
    with open(config, encoding='utf-8') as stream:
        specs = camera_specs(yaml.safe_load(stream))
    for spec in specs:
        result.append(Node(package='usb_cam', executable='usb_cam_node_exe', name='usb_camera',
                           namespace=spec['namespace'], parameters=[spec['parameters']],
                           condition=IfCondition(hardware), output='screen'))
        result.append(Node(package='rm_search', executable='search_node', name='search_' + spec['camera'],
                           parameters=[config, {'input_backend': 'usb_cam', 'image_topic': spec['topic']}],
                           condition=IfCondition(hardware), output='screen'))
    return result


def generate_launch_description():
    share = get_package_share_directory('rm_vision_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=os.path.join(share, 'config', 'multicamera.yaml')),
        DeclareLaunchArgument('hardware', default_value='false', description='Open main and four auxiliary cameras'),
        DeclareLaunchArgument('simulate_serial', default_value='true', description='Use in-process firmware simulator'),
        DeclareLaunchArgument('camera', default_value='hik', description='Industrial camera: hik or mv'),
        OpaqueFunction(function=create_nodes),
    ])
