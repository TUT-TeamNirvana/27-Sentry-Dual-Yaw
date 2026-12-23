import math
import struct
import sys
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'rm_vision_manager'))
from rm_vision_manager.protocol import (Packet, StreamDecoder, crc16, encode, decode,
                                       search_packet, tracking_packet, feedback_packet,
                                       FirmwareSimulator, command_fresh)


class ProtocolTest(unittest.TestCase):
    def test_crc_reference(self):
        self.assertEqual(crc16(b'123456789'), 0x29b1)

    def test_search_golden_and_roundtrip(self):
        p = search_packet(42, True, .5, -.1)
        wire = encode(p)
        self.assertEqual(wire[:12], bytes.fromhex('5256020101012a0000000800'))
        self.assertEqual(wire[12:20], struct.pack('<ff', .5, -.1))
        self.assertEqual(decode(wire), p)

    def test_wrapped_pi_and_pitch_limits_survive_float32(self):
        for yaw in (-math.pi, math.pi):
            for pitch in (-math.pi/2, math.pi/2):
                self.assertEqual(decode(encode(search_packet(1, True, yaw, pitch))).mode, 1)

    def test_tracking_retains_model_yaw_and_all_fields(self):
        values = tuple(float(i) for i in range(11))
        p = tracking_packet(3, True, 'guard', 4, values)
        self.assertEqual(decode(encode(p)), p)
        self.assertEqual(p.payload[:2], bytes([6, 4]))
        self.assertEqual(struct.unpack('<11f', p.payload[2:]), values)

    def test_invalid_commands_clear_payload(self):
        for p in [search_packet(1, False, 9., 9.), tracking_packet(2, False, '', 0, ())]:
            self.assertEqual(decode(encode(p)).payload, b'')

    def test_crc_and_length_and_semantics_rejected(self):
        good = encode(search_packet(1, True, 0., 0.))
        for corrupt in (good[:-1], good[:-1] + bytes([good[-1] ^ 1])):
            with self.assertRaises(ValueError): decode(corrupt)
        for p in (Packet(1, 8, True, 1, b''), Packet(1, 1, True, 1, b''),
                  Packet(1, 1, False, 1, b'bad'), Packet(9, 1, False, 1, b'')):
            with self.assertRaises(ValueError): encode(p)
        with self.assertRaises(ValueError): search_packet(1, True, float('nan'), 0.)
        with self.assertRaises(ValueError): tracking_packet(1, True, 'unknown', 4, (0.,)*11)

    def test_stream_partial_noise_crc_and_concatenated_frames(self):
        a, b = encode(search_packet(1, True, 0., 0.)), encode(search_packet(2, False, 0., 0.))
        decoder = StreamDecoder()
        self.assertEqual(decoder.feed(b'noise' + a[:5]), [])
        self.assertEqual(decoder.feed(a[5:] + b), [decode(a), decode(b)])
        damaged = bytearray(a); damaged[-1] ^= 1
        self.assertEqual(decoder.feed(damaged + b), [decode(b)])

    def test_feedback_and_simulated_mode_switch_watchdog(self):
        sim = FirmwareSimulator()
        reply = sim.receive(encode(search_packet(10, True, .4, .1)), 1.)
        p = decode(reply)
        self.assertEqual((p.kind, p.mode, p.sequence), (2, 1, 10))
        self.assertTrue(p.valid)
        sim.receive(encode(tracking_packet(11, True, '1', 4, (0.,)*11)), 1.1)
        self.assertEqual(sim.mode, 2)
        sim.tick(1.301)
        self.assertFalse(sim.valid)
        sim.receive(encode(search_packet(12, False, 0., 0.)), 1.4)
        self.assertIsNone(sim.setpoint)

    def test_stale_or_future_command_is_invalid(self):
        self.assertTrue(command_fresh(1., 1.05))
        self.assertFalse(command_fresh(1., 1.2))
        self.assertFalse(command_fresh(2., 1.))
        self.assertFalse(command_fresh(float('nan'), 1.))

if __name__ == '__main__': unittest.main()
