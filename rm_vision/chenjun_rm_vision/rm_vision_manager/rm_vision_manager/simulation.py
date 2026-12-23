"""Deterministic portable replay; no ROS, serial device, image or hardware access."""
import json
from .core import Candidate, Feedback, Manager, Observation, SEARCH
from .protocol import FirmwareSimulator, search_packet, tracking_packet, encode, decode


def run_scenario():
    m = Manager(stable_frames=2)
    firmware = FirmwareSimulator()
    events = []
    c = None
    for t in (1., 1.01, 1.02, 1.2, 1.321, 1.34):
        obs = None
        if c and t in (1.01, 1.02, 1.2):
            real = t != 1.2
            obs = Observation(t, c.token, '1', .2, real, True, t if real else 1.02,
                              (0., 0., 0., 0., 0., 0., 0., 0., .26, .26, 0.))
        candidates = [Candidate('1', .2, t, 'front')] if t in (1., 1.34) else []
        c = m.step(t, candidates, Feedback(t, 0.), obs)
        packet = (search_packet(c.sequence, c.valid, c.yaw, c.pitch) if c.mode == SEARCH else
                  tracking_packet(c.sequence, c.valid, c.id, 4, c.target or ()))
        reply = decode(firmware.receive(encode(packet), t))
        assert (reply.mode, reply.valid, reply.sequence) == (c.mode, c.valid, c.sequence)
        events.append(dict(time=t, mode=c.mode, valid=c.valid, token=c.token,
                           aux_enabled=c.search_enabled, sequence=c.sequence))
    return events


def main():
    print(json.dumps(run_scenario(), indent=2))


if __name__ == '__main__': main()
