import os
import sys
from ament_index_python.packages import get_package_share_directory
sys.path.append(os.path.join(get_package_share_directory('rm_vision_bringup'), 'launch'))


def generate_launch_description():

    from common import launch_params, robot_state_publisher, node_params, tracker_node
    from launch_ros.actions import Node
    from launch import LaunchDescription

    detector_affinity = os.environ.get('RM_VISION_TEST_DETECTOR_AFFINITY')
    detector_threads = os.environ.get('RM_VISION_TEST_DETECTOR_OPENCV_THREADS')
    detector_parameters = [node_params]
    if detector_threads is not None:
        detector_parameters.append({'opencv_threads': int(detector_threads)})

    detector_node = Node(
        package='armor_detector',
        executable='armor_detector_node',
        emulate_tty=True,
        output='both',
        prefix=f'taskset -c {detector_affinity}' if detector_affinity else None,
        parameters=detector_parameters,
        arguments=['--ros-args', '--log-level',
                   'armor_detector:='+launch_params['detector_log_level']],
    )

    return LaunchDescription([
        robot_state_publisher,
        detector_node,
        tracker_node,
    ])
