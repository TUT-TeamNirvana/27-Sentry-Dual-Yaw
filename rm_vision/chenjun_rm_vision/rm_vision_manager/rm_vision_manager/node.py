"""ROS adapter; pure policy lives in core.py."""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from std_msgs.msg import Bool
from rm_vision_interfaces.msg import (SearchArmors, GimbalFeedback, TrackerObservation,
                                      VisionCommand, Handoff)
from .core import Candidate, Feedback, Manager, Observation, SEARCH


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class VisionManager(Node):
    def __init__(self):
        super().__init__('rm_vision_manager')
        def param(name, default):
            return self.declare_parameter(name, default).value
        ids = param('priority_ids', ['1', '2', '3', '4', '5', 'outpost', 'guard', 'base'])
        ranks = param('priority_ranks', [0] * 8)
        if len(ids) != len(ranks) or len(set(ids)) != len(ids):
            raise ValueError('priority_ids and ranks must have equal length and unique IDs')
        self.policy = Manager(priorities=dict(zip(ids, ranks)), **{
            name: param(name, default) for name, default in {
                'loss_timeout': .3, 'handoff_timeout': 2., 'candidate_timeout': .2,
                'feedback_timeout': .2, 'observation_timeout': .2,
                'direction_tolerance': .35, 'stable_frames': 3, 'search_pitch': 0.}.items()})
        self.candidates = {}
        self.feedback = self.observation = None
        self.last_now = None
        self.last_reset = False
        self.create_subscription(SearchArmors, '/search/armors', self.on_search, qos_profile_sensor_data)
        self.create_subscription(GimbalFeedback, '/vision/feedback', self.on_feedback, 1)
        self.create_subscription(TrackerObservation, '/tracker/observation', self.on_observation,
                                 qos_profile_sensor_data)
        self.command_pub = self.create_publisher(VisionCommand, '/vision/command', 1)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.enable_pub = self.create_publisher(Bool, '/search/enabled', latched)
        self.handoff_pub = self.create_publisher(Handoff, '/vision/handoff', latched)
        self.create_timer(.02, self.tick)

    def on_search(self, msg):
        stamp = seconds(msg.header.stamp)
        previous = self.candidates.get(msg.camera)
        if previous is None or stamp > previous[0]:
            self.candidates[msg.camera] = (stamp, [Candidate(a.id, a.yaw_base, stamp, msg.camera)
                                                   for a in msg.armors])

    def on_feedback(self, msg):
        stamp = seconds(msg.header.stamp)
        if self.feedback is None or stamp > self.feedback.stamp:
            self.feedback = Feedback(stamp, msg.yaw_base)
            if msg.reset_tracker and not self.last_reset:
                self.policy.reset(stamp)
                self.candidates.clear()
                self.observation = None
            self.last_reset = msg.reset_tracker

    def on_observation(self, msg):
        stamp = seconds(msg.header.stamp)
        if self.observation is None or stamp > self.observation.stamp:
            self.observation = Observation(stamp, msg.token, msg.id, msg.yaw_base,
                                           msg.matched, msg.stable,
                                           seconds(msg.last_match_stamp), msg.target)

    def tick(self):
        stamp = self.get_clock().now().to_msg()
        now = seconds(stamp)
        if self.last_now is not None and now < self.last_now:
            self.candidates.clear()
            self.feedback = self.observation = None
        self.last_now = now
        c = self.policy.step(now, [c for _, cs in self.candidates.values() for c in cs],
                             self.feedback, self.observation)
        msg = VisionCommand()
        msg.header.stamp, msg.header.frame_id = stamp, 'base_link' if c.mode == SEARCH else 'odom'
        msg.mode, msg.valid, msg.sequence, msg.token, msg.id = c.mode, c.valid, c.sequence, c.token, c.id
        msg.yaw_setpoint, msg.pitch_setpoint = c.yaw, c.pitch
        if c.target is not None:
            msg.target = c.target
        self.command_pub.publish(msg)
        self.enable_pub.publish(Bool(data=c.search_enabled))
        h = Handoff()
        h.header.stamp, h.header.frame_id = stamp, 'base_link'
        h.token, h.active, h.id = c.token, self.policy.held is not None, c.id
        h.tracking = c.mode != SEARCH
        h.yaw_base = self.policy.held.yaw if self.policy.held else 0.
        h.direction_tolerance = self.policy.direction_tolerance
        self.handoff_pub.publish(h)


def main(args=None):
    rclpy.init(args=args)
    node = VisionManager()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
