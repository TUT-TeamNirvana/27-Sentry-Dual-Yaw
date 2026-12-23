"""Experimental v2 wire format; deliberately incompatible with original packed structs."""
from dataclasses import dataclass
import math
import struct

MAGIC, VERSION = b'RV', 2
HEADER = struct.Struct('<2sBBBBIH')
PI_F32 = struct.unpack('<f', struct.pack('<f', math.pi))[0]
SEARCH, TRACKING, COMMAND, FEEDBACK = 1, 2, 1, 2
IDS = {'outpost': 0, '1': 1, '2': 2, '3': 3, '4': 4, '5': 5, 'guard': 6, 'base': 7}


@dataclass(frozen=True)
class Packet:
    kind: int
    mode: int
    valid: bool
    sequence: int
    payload: bytes


def crc16(data):
    crc = 0xffff
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ (0x1021 if crc & 0x8000 else 0)) & 0xffff
    return crc


def _validate(p):
    if p.kind not in (COMMAND, FEEDBACK) or p.mode not in (SEARCH, TRACKING):
        raise ValueError('unknown kind or mode')
    if not 0 <= p.sequence <= 0xffffffff:
        raise ValueError('sequence outside uint32')
    if p.kind == COMMAND:
        size = (8 if p.mode == SEARCH else 46) if p.valid else 0
    else:
        size = 22
    if len(p.payload) != size:
        raise ValueError('payload inconsistent with mode/valid')
    if p.kind == COMMAND and p.valid:
        if p.mode == SEARCH:
            values = struct.unpack('<ff', p.payload)
            if not -PI_F32 <= values[0] <= PI_F32 or not -PI_F32/2 <= values[1] <= PI_F32/2:
                raise ValueError('search angles outside wrapped yaw / pitch range')
        else:
            id, n, *values = struct.unpack('<BB11f', p.payload)
            if id > 7 or n not in (2, 3, 4):
                raise ValueError('unknown armor ID or count')
        if not all(math.isfinite(v) for v in values):
            raise ValueError('nonfinite control state')
    if p.kind == FEEDBACK:
        color, reset, *values = struct.unpack('<BB5f', p.payload)
        if color > 1 or reset > 1 or not all(math.isfinite(v) for v in values):
            raise ValueError('invalid feedback')


def encode(p):
    _validate(p)
    data = HEADER.pack(MAGIC, VERSION, p.kind, p.mode, int(p.valid), p.sequence, len(p.payload)) + p.payload
    return data + struct.pack('<H', crc16(data))


def decode(data):
    if len(data) < HEADER.size + 2:
        raise ValueError('short frame')
    magic, version, kind, mode, flags, sequence, size = HEADER.unpack_from(data)
    if magic != MAGIC or version != VERSION or flags not in (0, 1):
        raise ValueError('invalid header')
    if size > 46 or len(data) != HEADER.size + size + 2:
        raise ValueError('invalid frame length')
    if crc16(data[:-2]) != struct.unpack('<H', data[-2:])[0]:
        raise ValueError('CRC mismatch')
    p = Packet(kind, mode, bool(flags), sequence, bytes(data[HEADER.size:-2]))
    _validate(p)
    return p


def search_packet(sequence, valid, yaw, pitch):
    p = Packet(COMMAND, SEARCH, valid, sequence, struct.pack('<ff', yaw, pitch) if valid else b'')
    _validate(p)
    return p


def tracking_packet(sequence, valid, id, armors_num, values):
    if valid and id not in IDS:
        raise ValueError('unknown armor ID')
    payload = struct.pack('<BB11f', IDS[id], armors_num, *values) if valid else b''
    p = Packet(COMMAND, TRACKING, valid, sequence, payload)
    _validate(p)
    return p


def feedback_packet(sequence, mode, valid, yaw_base=0., pitch_base=0.,
                    odom_roll=0., odom_pitch=0., odom_yaw=0., color=0, reset=False):
    p = Packet(FEEDBACK, mode, valid, sequence,
               struct.pack('<BB5f', color, int(reset), yaw_base, pitch_base,
                           odom_roll, odom_pitch, odom_yaw))
    _validate(p)
    return p


class StreamDecoder:
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        self.buffer.extend(data)
        packets = []
        while len(self.buffer) >= 2:
            start = self.buffer.find(MAGIC)
            if start < 0:
                self.buffer[:] = self.buffer[-1:] if self.buffer[-1:] == MAGIC[:1] else b''
                break
            del self.buffer[:start]
            if len(self.buffer) < HEADER.size:
                break
            _, version, kind, mode, flags, _, size = HEADER.unpack_from(self.buffer)
            if version != VERSION or kind not in (1, 2) or mode not in (1, 2) or flags > 1 or size > 46:
                del self.buffer[0]
                continue
            length = HEADER.size + size + 2
            if len(self.buffer) < length:
                break
            try:
                packet = decode(self.buffer[:length])
            except ValueError:
                del self.buffer[0]
                continue
            packets.append(packet)
            del self.buffer[:length]
        return packets


def command_fresh(stamp, now, timeout=.1):
    return math.isfinite(stamp) and math.isfinite(now) and 0 <= now - stamp <= timeout


class FirmwareSimulator:
    """Mode/valid/watchdog contract only; no dynamics or real aiming implementation."""
    def __init__(self, watchdog=.2):
        self.watchdog = watchdog
        self.mode, self.valid, self.sequence = SEARCH, False, 0
        self.last_command = -math.inf
        self.setpoint = None

    def receive(self, wire, now):
        p = decode(wire)
        if p.kind != COMMAND:
            raise ValueError('firmware expects command')
        self.mode, self.valid, self.sequence = p.mode, p.valid, p.sequence
        self.last_command = now
        self.setpoint = struct.unpack('<ff', p.payload) if p.valid and p.mode == SEARCH else None
        return self.feedback()

    def tick(self, now):
        if now - self.last_command >= self.watchdog:
            self.valid = False
            self.setpoint = None

    def feedback(self):
        return encode(feedback_packet(self.sequence, self.mode, self.valid,
                                      *(self.setpoint or (0., 0.))))
