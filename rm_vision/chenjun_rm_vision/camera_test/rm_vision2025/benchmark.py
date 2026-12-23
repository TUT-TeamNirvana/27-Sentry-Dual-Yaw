#!/usr/bin/env python3
"""Run the repository's no-hardware launch with a repeatable image input."""

import argparse
import csv
import json
import os
import re
import signal
import subprocess
import time
from pathlib import Path

import cv2
import numpy as np
import psutil
import rclpy
import yaml
from auto_aim_interfaces.msg import Armors
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import StaticTransformBroadcaster


def thermal_c():
    values = []
    for path in Path('/sys/class/thermal').glob('thermal_zone*/temp'):
        try:
            value = int(path.read_text().strip()) / 1000
            if 0 < value < 150:
                values.append(value)
        except (OSError, ValueError):
            pass
    return max(values) if values else None


def camera_info_from_yaml(path):
    config = yaml.safe_load(path.read_text())
    info = CameraInfo()
    info.width = config['image_width']
    info.height = config['image_height']
    info.distortion_model = config['distortion_model']
    info.k = config['camera_matrix']['data']
    info.d = config['distortion_coefficients']['data']
    info.r = config['rectification_matrix']['data']
    info.p = config['projection_matrix']['data']
    return info


def process_role(proc):
    try:
        command = ' '.join(proc.cmdline())
        for name in ('armor_detector_node', 'armor_tracker_node', 'robot_state_publisher'):
            if name in command:
                return name
    except (psutil.NoSuchProcess, psutil.AccessDenied):
        pass
    return None


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--camera-info', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--fps', type=float, default=30)
    parser.add_argument('--idle-seconds', type=float, default=10)
    parser.add_argument('--active-seconds', type=float, default=60)
    parser.add_argument('--static-gimbal-tf', action='store_true')
    parser.add_argument('--big-core-ids', help='comma-separated CPU IDs for publisher and detector')
    parser.add_argument('--opencv-threads', type=int)
    parser.add_argument('--detector-opencv-threads', type=int)
    args = parser.parse_args()
    big_cores = None
    if args.big_core_ids:
        big_cores = sorted({int(cpu) for cpu in args.big_core_ids.split(',')})
        if len(big_cores) != 4 or not set(big_cores).issubset(os.sched_getaffinity(0)):
            raise ValueError('expected four available CPU IDs')
        os.sched_setaffinity(0, big_cores)
        if sorted(os.sched_getaffinity(0)) != big_cores:
            raise RuntimeError('publisher CPU affinity did not apply')
    if args.opencv_threads is not None:
        if args.opencv_threads <= 0:
            raise ValueError('OpenCV thread count must be positive')
        cv2.setNumThreads(args.opencv_threads)
        if cv2.getNumThreads() != args.opencv_threads:
            raise RuntimeError('publisher OpenCV thread count did not apply')
    args.output.mkdir(parents=True, exist_ok=True)
    info = camera_info_from_yaml(args.camera_info)
    sample = cv2.imread(str(args.source), cv2.IMREAD_COLOR)
    if sample is None:
        raise RuntimeError(f'cannot read image: {args.source}')
    if sample.shape[1] > info.width or sample.shape[0] > info.height:
        raise RuntimeError('source image exceeds camera info dimensions')
    canvas = np.zeros((info.height, info.width, 3), dtype=np.uint8)
    y = (info.height - sample.shape[0]) // 2
    x = (info.width - sample.shape[1]) // 2
    canvas[y:y + sample.shape[0], x:x + sample.shape[1]] = sample
    payload = canvas.tobytes()

    log = (args.output / 'launch.log').open('w')
    launch_env = os.environ.copy()
    if big_cores:
        launch_env['RM_VISION_TEST_DETECTOR_AFFINITY'] = ','.join(map(str, big_cores))
    else:
        launch_env.pop('RM_VISION_TEST_DETECTOR_AFFINITY', None)
    if args.detector_opencv_threads is not None:
        if args.detector_opencv_threads < 0:
            raise ValueError('detector OpenCV thread count must be nonnegative')
        launch_env['RM_VISION_TEST_DETECTOR_OPENCV_THREADS'] = str(args.detector_opencv_threads)
    else:
        launch_env.pop('RM_VISION_TEST_DETECTOR_OPENCV_THREADS', None)
    launch = subprocess.Popen(
        ['ros2', 'launch', 'rm_vision_bringup', 'no_hardware.launch.py'],
        stdout=log, stderr=subprocess.STDOUT, start_new_session=True, env=launch_env,
    )
    rclpy.init()
    node = Node('rm_vision2025_cpu_probe')
    static_tf_broadcaster = None
    if args.static_gimbal_tf:
        tf = TransformStamped()
        tf.header.stamp = node.get_clock().now().to_msg()
        tf.header.frame_id = 'odom'
        tf.child_frame_id = 'gimbal_link'
        tf.transform.rotation.w = 1.0
        static_tf_broadcaster = StaticTransformBroadcaster(node)
        static_tf_broadcaster.sendTransform(tf)
    image_pub = node.create_publisher(Image, '/image_raw', qos_profile_sensor_data)
    info_pub = node.create_publisher(CameraInfo, '/camera_info', qos_profile_sensor_data)
    received = []
    armor_counts = []

    def on_armors(msg):
        received.append(time.monotonic())
        armor_counts.append(len(msg.armors))

    node.create_subscription(Armors, '/detector/armors', on_armors, qos_profile_sensor_data)
    image = Image()
    image.width = info.width
    image.height = info.height
    image.encoding = 'bgr8'
    image.step = info.width * 3
    image.is_bigendian = False
    image.data = payload
    image.header.frame_id = info.header.frame_id = (
        'camera_optical_frame' if args.static_gimbal_tf else 'camera_link')
    tracked = {}
    publisher_affinity_verified = False
    publisher_thread_count = None
    detector_affinity_verified = False
    detector_thread_count = None
    rows = []
    published = 0
    skipped = 0
    process = psutil.Process(launch.pid)
    psutil.cpu_percent(interval=None)
    psutil.cpu_percent(interval=None, percpu=True)
    psutil.Process(os.getpid()).cpu_percent(interval=None)
    start = time.monotonic()
    end = start + args.idle_seconds + args.active_seconds
    next_publish = start + args.idle_seconds
    next_info = next_publish
    next_sample = start + 1
    period = 1 / args.fps
    try:
        while time.monotonic() < end:
            now = time.monotonic()
            if launch.poll() is not None:
                raise RuntimeError(f'launch exited early: {launch.returncode}')
            if big_cores and now >= start + args.idle_seconds:
                if not publisher_affinity_verified or not detector_affinity_verified:
                    raise RuntimeError('CPU affinity was not verified before image input')
            if now >= next_publish and now >= start + args.idle_seconds:
                stamp = node.get_clock().now().to_msg()
                image.header.stamp = stamp
                image_pub.publish(image)
                published += 1
                next_publish += period
                if now - next_publish >= period:
                    missed = int((now - next_publish) / period) + 1
                    next_publish += missed * period
                    skipped += missed
                if now >= next_info:
                    info.header.stamp = stamp
                    info_pub.publish(info)
                    next_info = now + 1
            rclpy.spin_once(node, timeout_sec=0.002)
            if now >= next_sample:
                if big_cores:
                    tids = [int(task.name) for task in Path('/proc/self/task').iterdir()]
                    if any(sorted(os.sched_getaffinity(tid)) != big_cores for tid in tids):
                        raise RuntimeError('a publisher thread is outside the selected CPUs')
                    publisher_affinity_verified = True
                    publisher_thread_count = len(tids)
                children = process.children(recursive=True)
                children.append(psutil.Process(os.getpid()))
                data = {'t': round(now - start, 3), 'phase': 'active' if now >= start + args.idle_seconds else 'idle',
                        'system_cpu_pct': psutil.cpu_percent(interval=None), 'load1': os.getloadavg()[0],
                        'thermal_max_c': thermal_c(), 'published': published, 'received': len(received)}
                for cpu, usage in enumerate(psutil.cpu_percent(interval=None, percpu=True)):
                    data[f'cpu{cpu}_pct'] = usage
                for child in children:
                    role = 'publisher_probe' if child.pid == os.getpid() else process_role(child)
                    if role is None:
                        continue
                    if child.pid not in tracked:
                        tracked[child.pid] = child
                        child.cpu_percent(interval=None)
                    try:
                        tracked_process = tracked[child.pid]
                        data[role + '_cpu_pct'] = tracked_process.cpu_percent(interval=None)
                        data[role + '_rss_mb'] = round(tracked_process.memory_info().rss / 1024**2, 2)
                        if big_cores and role == 'armor_detector_node':
                            task_dir = Path(f'/proc/{child.pid}/task')
                            tids = [int(task.name) for task in task_dir.iterdir()]
                            if any(sorted(os.sched_getaffinity(tid)) != big_cores for tid in tids):
                                raise RuntimeError('a detector thread is outside the selected CPUs')
                            detector_affinity_verified = True
                            detector_thread_count = len(tids)
                    except psutil.NoSuchProcess:
                        pass
                rows.append(data)
                next_sample += 1
            time.sleep(0.001)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        if launch.poll() is None:
            os.killpg(launch.pid, signal.SIGINT)
            try:
                launch.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(launch.pid, signal.SIGTERM)
                launch.wait(timeout=5)
        log.close()

    keys = sorted(set().union(*(row.keys() for row in rows)))
    with (args.output / 'samples.csv').open('w', newline='') as handle:
        writer = csv.DictWriter(handle, fieldnames=keys)
        writer.writeheader()
        writer.writerows(rows)
    detector_thread_logs = re.findall(r'OpenCV threads: (\d+)', (args.output / 'launch.log').read_text())
    detector_opencv_threads = int(detector_thread_logs[-1]) if detector_thread_logs else None
    result = {'commit': 'd2cc599acbbd31db13dc9ab425d5f784e90abce9',
              'source': str(args.source), 'image_size': [info.width, info.height],
              'fps_requested': args.fps, 'idle_seconds': args.idle_seconds,
              'active_seconds': args.active_seconds, 'published': published,
              'publish_skipped': skipped, 'detector_outputs': len(received),
              'outputs_with_armors': sum(count > 0 for count in armor_counts),
              'static_gimbal_tf': args.static_gimbal_tf,
              'publisher_affinity': sorted(os.sched_getaffinity(0)),
              'publisher_affinity_verified': publisher_affinity_verified,
              'publisher_thread_count_at_last_sample': publisher_thread_count,
              'detector_affinity_verified': detector_affinity_verified,
              'detector_thread_count_at_last_sample': detector_thread_count,
              'publisher_opencv_threads': cv2.getNumThreads(),
              'detector_opencv_threads': detector_opencv_threads,
              'detector_opencv_threads_override': args.detector_opencv_threads,
              'launch_exit_code': launch.returncode}
    (args.output / 'summary.json').write_text(json.dumps(result, indent=2) + '\n')
    expected_detector_threads = args.detector_opencv_threads
    if expected_detector_threads is None:
        expected_detector_threads = args.opencv_threads
    if expected_detector_threads not in (None, 0) and detector_opencv_threads != expected_detector_threads:
        raise RuntimeError('detector OpenCV thread count was not verified')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
