"""The sole v2 serial outlet. Simulation is the default; real mode requires v2 firmware."""
import math
import struct
import time
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import UInt8
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster
from rm_vision_interfaces.msg import VisionCommand, GimbalFeedback
from .node import seconds
from .transport import StampOrder, AckWindow
from .geometry import quaternion, base_rotation
from .protocol import (COMMAND, FEEDBACK, SEARCH, FirmwareSimulator, StreamDecoder,
                       command_fresh, encode, search_packet, tracking_packet)


class SerialV2(Node):
    def __init__(self):
        super().__init__('vision_serial_v2')
        self.simulate = self.declare_parameter('simulate', True).value
        self.device = self.declare_parameter('device', '/dev/ttyACM0').value
        self.baud = self.declare_parameter('baud_rate', 115200).value
        self.command_timeout = self.declare_parameter('command_timeout', .1).value
        self.timestamp_offset = self.declare_parameter('timestamp_offset', 0.).value
        if not math.isfinite(self.command_timeout) or self.command_timeout <= 0:
            raise ValueError('command_timeout must be finite and positive')
        self.serial = None
        self.firmware = FirmwareSimulator()
        if not self.simulate:
            import serial
            self.serial = serial.Serial(self.device, self.baud, timeout=0, write_timeout=.05)
            self.get_logger().warn('Experimental protocol v2: firmware must implement docs/protocol-v2.md')
        self.decoder = StreamDecoder()
        self.order = StampOrder()
        self.acks = AckWindow(.1)
        self.command = None
        self.command_received = -math.inf
        self.last_reset = False
        self.pending_colors = {}
        self.desired_color = None
        self.color_clients = [AsyncParameterClient(self, '/armor_detector')]
        self.reset_client = self.create_client(Trigger, '/tracker/reset')
        self.reset_pending = False
        self.tf = TransformBroadcaster(self)
        self.pub = self.create_publisher(GimbalFeedback, '/vision/feedback', 1)
        self.color_pub = self.create_publisher(UInt8, '/vision/detect_color',
                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(VisionCommand, '/vision/command', self.on_command, 1)
        self.create_timer(.02, self.tick)

    def on_command(self, msg):
        stamp = seconds(msg.header.stamp)
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.order.observe(now):
            self.command = None
            self.acks.clear()
        if self.order.accept(stamp, now, self.command_timeout):
            self.command, self.command_received = msg, time.monotonic()

    def packet(self):
        msg = self.command
        if msg is None:
            return search_packet(0, False, 0., 0.)
        now = self.get_clock().now().nanoseconds * 1e-9
        fresh = (command_fresh(seconds(msg.header.stamp), now, self.command_timeout) and
                 time.monotonic() - self.command_received <= self.command_timeout)
        valid = msg.valid and fresh
        if msg.mode == SEARCH:
            if valid and msg.header.frame_id != 'base_link':
                raise ValueError('SEARCH setpoints must be base-relative')
            return search_packet(msg.sequence, valid, msg.yaw_setpoint, msg.pitch_setpoint)
        if msg.mode != 2:
            raise ValueError('unknown command mode')
        t = msg.target
        if valid and (not t.tracking or t.header.frame_id != 'odom' or
                      not command_fresh(seconds(t.header.stamp), now, .3)):
            valid = False
        values = (t.position.x, t.position.y, t.position.z, t.yaw,
                  t.velocity.x, t.velocity.y, t.velocity.z, t.v_yaw,
                  t.radius_1, t.radius_2, t.dz)
        return tracking_packet(msg.sequence, valid, t.id, t.armors_num, values)

    def tick(self):
        if self.order.observe(self.get_clock().now().nanoseconds * 1e-9):
            self.command = None
            self.acks.clear()
            self.decoder = StreamDecoder()
        try:
            packet = self.packet()
        except (ValueError, OverflowError, struct.error) as error:
            self.get_logger().error(f'Invalid manager command: {error}')
            packet = search_packet(self.command.sequence if self.command else 0, False, 0., 0.)
        wire = encode(packet)
        self.acks.record(packet, time.monotonic())
        if self.simulate:
            replies = self.decoder.feed(self.firmware.receive(wire, time.monotonic()))
        else:
            # Fail visibly on IO errors; no recursive reconnect/degradation in this version.
            if self.serial.write(wire) != len(wire):
                raise IOError('partial serial command write')
            replies = self.decoder.feed(self.serial.read(min(self.serial.in_waiting, 4096)))
        for reply in replies:
            if reply.kind == FEEDBACK and self.acks.accept(reply, time.monotonic()):
                self.publish_feedback(reply)
        self.update_detector_color()
        if self.reset_pending and self.reset_client.service_is_ready():
            self.reset_client.call_async(Trigger.Request())
            self.reset_pending = False

    def publish_feedback(self, packet):
        color, reset, yaw, pitch, roll_o, pitch_o, yaw_o = struct.unpack('<BB5f', packet.payload)
        stamp = self.get_clock().now().to_msg()
        msg = GimbalFeedback()
        msg.header.stamp, msg.header.frame_id = stamp, 'base_link'
        msg.active_mode, msg.accepted_valid = packet.mode, packet.valid
        msg.accepted_sequence = packet.sequence
        msg.yaw_base, msg.pitch_base = yaw, pitch
        msg.odom_roll, msg.odom_pitch, msg.odom_yaw = roll_o, pitch_o, yaw_o
        msg.detect_color, msg.reset_tracker = color, bool(reset)
        self.pub.publish(msg)
        self.color_pub.publish(UInt8(data=color))
        self.desired_color = color
        if reset and not self.last_reset:
            self.reset_pending = True
        self.last_reset = bool(reset)
        # Rotational base frame shares the gimbal pivot; no odometry translation is fabricated.
        q_odom_gimbal = quaternion(roll_o, pitch_o, yaw_o)
        q_base = base_rotation(q_odom_gimbal, yaw, pitch)
        q_relative = quaternion(0., -pitch, yaw)
        transforms = []
        for parent, child, q in [('odom', 'base_link', q_base), ('base_link', 'gimbal_link', q_relative)]:
            transform = TransformStamped()
            transform.header.stamp = (self.get_clock().now() + Duration(
                seconds=self.timestamp_offset)).to_msg()
            transform.header.frame_id, transform.child_frame_id = parent, child
            transform.transform.rotation.x, transform.transform.rotation.y = q[0], q[1]
            transform.transform.rotation.z, transform.transform.rotation.w = q[2], q[3]
            transforms.append(transform)
        self.tf.sendTransform(transforms)

    def update_detector_color(self):
        if self.desired_color is None:
            return
        for client in self.color_clients:
            state = self.pending_colors.get(client)
            if state is not None:
                wanted, future, applied = state
                if future is not None:
                    if not future.done():
                        continue
                    result = future.result()
                    applied = bool(result and all(r.successful for r in result.results))
                    self.pending_colors[client] = (wanted, None, applied)
                if wanted == self.desired_color and applied:
                    continue
            if client.service_is_ready():
                future = client.set_parameters([Parameter('detect_color', value=int(self.desired_color))])
                self.pending_colors[client] = (self.desired_color, future, False)

    def destroy_node(self):
        if self.serial:
            self.serial.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SerialV2()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
