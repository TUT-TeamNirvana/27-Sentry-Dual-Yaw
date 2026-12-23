import sys
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'rm_vision_manager'))
from rm_vision_manager.transport import StampOrder, AckWindow
from rm_vision_manager.protocol import search_packet, feedback_packet, tracking_packet

class TransportTest(unittest.TestCase):
    def test_clock_rollback_accepts_new_epoch_and_rejects_old_future_stamp(self):
        order = StampOrder()
        self.assertTrue(order.accept(100., 100.))
        self.assertFalse(order.accept(100., 100.01))
        self.assertTrue(order.observe(1.))
        self.assertTrue(order.accept(1., 1.))
        self.assertFalse(order.accept(100.1, 1.01))

    def test_ack_must_correspond_to_recent_actual_send(self):
        window = AckWindow(.1)
        self.assertFalse(window.accept(feedback_packet(4, 1, True), 1.))
        window.record(search_packet(4, True, .1, 0.), 1.)
        self.assertTrue(window.accept(feedback_packet(4, 1, True), 1.05))
        self.assertFalse(window.accept(feedback_packet(4, 2, True), 1.05))
        self.assertFalse(window.accept(feedback_packet(4, 1, False), 1.05))
        # Retransmitting the same sequence must not extend an old ACK's freshness.
        window.record(search_packet(4, True, .1, 0.), 1.09)
        self.assertFalse(window.accept(feedback_packet(4, 1, True), 1.11))
        for t in (2.2, 2.21):
            window.record(search_packet(4, True, .1, 0.), t)
            self.assertFalse(window.accept(feedback_packet(4, 1, True), t + .001))

    def test_ack_wrap_and_clock_epoch_clear(self):
        window = AckWindow(.1)
        for seq in (0xffffffff, 0):
            window.record(search_packet(seq, False, 0., 0.), 1.)
            self.assertTrue(window.accept(feedback_packet(seq, 1, False), 1.01))
        window.clear()
        self.assertFalse(window.accept(feedback_packet(0, 1, False), 1.02))
