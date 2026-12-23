"""Testable timestamp ordering and serial feedback age policies."""
import math


class StampOrder:
    def __init__(self):
        self.now = self.stamp = -math.inf

    def observe(self, now):
        rollback = now < self.now
        if rollback:
            self.stamp = -math.inf
        self.now = now
        return rollback

    def accept(self, stamp, now, timeout=.1):
        self.observe(now)
        if (not math.isfinite(stamp) or not math.isfinite(now)
                or not 0 <= now - stamp <= timeout or stamp <= self.stamp):
            return False
        self.stamp = stamp
        return True


class AckWindow:
    def __init__(self, timeout=.1):
        self.timeout = timeout
        self.sent = {}

    def clear(self):
        self.sent.clear()

    def record(self, packet, monotonic):
        # Preserve first-send time even for repeated invalid/watchdog commands.
        first = self.sent.get(packet.sequence, (None, None, monotonic))[2]
        self.sent[packet.sequence] = (packet.mode, packet.valid, first)
        self.sent = {s: v for s, v in self.sent.items()
                     if s == packet.sequence or monotonic - v[2] <= max(1., self.timeout)}

    def accept(self, reply, monotonic):
        sent = self.sent.get(reply.sequence)
        return bool(sent and reply.mode == sent[0] and reply.valid == sent[1]
                    and 0 <= monotonic - sent[2] <= self.timeout)
