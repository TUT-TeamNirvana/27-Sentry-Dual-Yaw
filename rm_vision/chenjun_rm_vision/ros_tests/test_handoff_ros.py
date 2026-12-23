"""Real DDS/TF/tracker test with synthetic 3D detections, no camera or serial hardware.
Run after a Humble colcon build: python3 -m unittest discover -s ros_tests -v
Use an unused ROS_DOMAIN_ID to isolate this test from other ROS processes.
"""
import math
import os
import subprocess
import time
import unittest
import rclpy
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from auto_aim_interfaces.msg import Armor, Armors
from rm_vision_interfaces.msg import SearchArmors, SearchArmor, VisionCommand
from std_msgs.msg import Bool


class RosHandoffTest(unittest.TestCase):
    def test_real_tracker_handoff_and_loss(self):
        rclpy.init()
        node = rclpy.create_node('handoff_integration_test')
        processes = []
        try:
            for package, executable, params in [
                ('rm_vision_manager', 'manager', ['stable_frames:=2']),
                ('rm_vision_manager', 'serial_v2', ['simulate:=true']),
                ('armor_tracker', 'armor_tracker_node', ['managed_handoff:=true',
                 'tracker.tracking_thres:=1', 'tracker.max_match_distance:=0.5'])]:
                command = ['ros2', 'run', package, executable, '--ros-args']
                for param in params:
                    command += ['-p', param]
                processes.append(subprocess.Popen(command))
            candidates = node.create_publisher(SearchArmors, '/search/armors', qos_profile_sensor_data)
            armors = node.create_publisher(Armors, '/detector/armors', qos_profile_sensor_data)
            received = []
            node.create_subscription(VisionCommand, '/vision/command', received.append, 10)
            def spin_until(predicate, seconds=5., publish=None):
                deadline = time.monotonic() + seconds
                while time.monotonic() < deadline:
                    for process in processes:
                        self.assertIsNone(process.poll(), 'a test node exited')
                    if publish:
                        publish()
                    rclpy.spin_once(node, timeout_sec=.03)
                    if predicate():
                        return
                self.fail('ROS condition timed out')
            spin_until(lambda: candidates.get_subscription_count() > 0 and
                       armors.get_subscription_count() > 0 and bool(received))
            def publish_search():
                msg = SearchArmors()
                msg.header.stamp = node.get_clock().now().to_msg()
                msg.header.frame_id = 'base_link'
                msg.camera = 'front'
                msg.armors = [SearchArmor(id='1', yaw_base=.2, confidence=.99)]
                candidates.publish(msg)
            spin_until(lambda: any(c.mode == 1 and c.valid for c in received), publish=publish_search)
            token = received[-1].token
            def publish_armor(id):
                msg = Armors()
                msg.header.stamp = (node.get_clock().now() - Duration(seconds=.05)).to_msg()
                msg.header.frame_id = 'odom'
                if id:
                    a = Armor()
                    a.number, a.type = id, 'small'
                    a.pose.position.x, a.pose.position.z = 3., .2
                    a.pose.orientation.w = 1.
                    msg.armors = [a]
                armors.publish(msg)
            # Wrong ID must never produce a valid TRACKING command.
            until = time.monotonic() + .3
            while time.monotonic() < until:
                publish_armor('2')
                rclpy.spin_once(node, timeout_sec=.03)
            self.assertFalse(any(c.mode == 2 and c.valid for c in received))
            spin_until(lambda: any(c.mode == 2 and c.valid for c in received),
                       seconds=1., publish=lambda: publish_armor('1'))
            track = next(c for c in reversed(received) if c.mode == 2 and c.valid)
            self.assertEqual(track.target.id, '1')
            self.assertEqual(track.token, token)
            received.clear()
            started = time.monotonic()
            spin_until(lambda: any(c.mode == 1 for c in received), seconds=1.,
                       publish=lambda: publish_armor(None))
            elapsed = time.monotonic() - started
            self.assertGreater(elapsed, .15)
            self.assertLess(elapsed, .7) # no additional 1 s tracker loss wait
        finally:
            for process in processes:
                process.terminate()
            for process in processes:
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
            node.destroy_node()
            rclpy.shutdown()

if __name__ == '__main__': unittest.main()
