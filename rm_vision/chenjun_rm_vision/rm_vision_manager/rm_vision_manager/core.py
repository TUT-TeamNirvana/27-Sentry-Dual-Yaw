"""Clock-injected search/handoff policy. All times use the same ROS clock in seconds."""
from dataclasses import dataclass
import math
import secrets
from typing import Any, Mapping, Optional, Sequence

SEARCH, TRACKING = 1, 2


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def pixel_yaw(u, width, horizontal_fov, mount_yaw, mirrored=False):
    if not all(math.isfinite(v) for v in (u, width, horizontal_fov, mount_yaw)):
        raise ValueError('nonfinite camera geometry')
    if width <= 0 or not 0 <= u <= width or not 0 < horizontal_fov < 2 * math.pi:
        raise ValueError('invalid camera geometry')
    offset = (.5 - u / width) * horizontal_fov
    return wrap(mount_yaw + (-offset if mirrored else offset))


@dataclass(frozen=True)
class Candidate:
    id: str
    yaw: float
    stamp: float
    camera: str


@dataclass(frozen=True)
class Feedback:
    stamp: float
    yaw: float


@dataclass(frozen=True)
class Observation:
    stamp: float
    token: int
    id: str
    yaw: float
    matched: bool
    stable: bool
    last_match: float
    target: Any


@dataclass(frozen=True)
class Command:
    mode: int
    valid: bool
    sequence: int
    token: int
    id: str
    yaw: float
    pitch: float
    search_enabled: bool
    target: Any = None


class Manager:
    def __init__(self, priorities: Optional[Mapping[str, int]] = None, loss_timeout=.3,
                 handoff_timeout=2., candidate_timeout=.2, feedback_timeout=.2,
                 observation_timeout=.2, direction_tolerance=.35, stable_frames=3,
                 search_pitch=0.):
        for value in (loss_timeout, handoff_timeout, candidate_timeout, feedback_timeout,
                      observation_timeout, direction_tolerance):
            if not math.isfinite(value) or value <= 0:
                raise ValueError('timeouts and tolerance must be positive and finite')
        if stable_frames < 1 or not math.isfinite(search_pitch):
            raise ValueError('invalid stability or pitch')
        self.priorities = dict(priorities or {})
        self.loss_timeout, self.handoff_timeout = loss_timeout, handoff_timeout
        self.candidate_timeout, self.feedback_timeout = candidate_timeout, feedback_timeout
        self.observation_timeout = observation_timeout
        self.direction_tolerance, self.stable_frames = direction_tolerance, stable_frames
        self.search_pitch = search_pitch
        self.sequence = 0
        self.token = secrets.randbits(32) << 32
        self.last_now = None
        self.minimum_stamp = -math.inf
        self.reset()

    def reset(self, minimum_stamp=-math.inf):
        self.mode = SEARCH
        self.held = None
        self.selected_at = None
        self.matches = 0
        self.last_image = -math.inf
        self.last_match = -math.inf
        self.target = None
        self.target_stamp = -math.inf
        self.minimum_stamp = minimum_stamp

    @staticmethod
    def fresh(stamp, now, timeout):
        return math.isfinite(stamp) and 0 <= now - stamp <= timeout

    def step(self, now: float, candidates: Sequence[Candidate], feedback: Optional[Feedback],
             observation: Optional[Observation]) -> Command:
        if not math.isfinite(now):
            raise ValueError('nonfinite time')
        if self.last_now is not None and now < self.last_now:
            self.reset(now)
        self.last_now = now
        self.sequence = (self.sequence + 1) & 0xffffffff
        feedback_ok = feedback is not None and math.isfinite(feedback.yaw) and self.fresh(
            feedback.stamp, now, self.feedback_timeout)
        o = observation
        if self.mode == SEARCH and now - self.last_image > self.observation_timeout:
            self.matches = 0
        # A fresh conflicting image for this candidate breaks consecutive stability.
        if (self.mode == SEARCH and o is not None and self.held is not None
                and o.token == self.token and o.stamp > self.last_image
                and self.fresh(o.stamp, now, self.observation_timeout)
                and o.id != self.held.id):
            self.matches = 0
            self.last_image = o.stamp
        obs_ok = (o is not None and self.held is not None and o.token == self.token
                  and o.id == self.held.id and math.isfinite(o.yaw)
                  and self.fresh(o.stamp, now, self.observation_timeout)
                  and self.selected_at <= o.stamp and o.last_match <= o.stamp)
        # Count distinct, real matched images. Repeated timer ticks never build stability.
        if obs_ok and o.stamp > self.last_image:
            self.last_image = o.stamp
            real = (o.matched and math.isfinite(o.last_match)
                    and o.last_match == o.stamp
                    and abs(wrap(o.yaw - self.held.yaw)) <= self.direction_tolerance)
            if self.mode == TRACKING:
                # Once tracking, the target can move away from the initial search bearing.
                real = o.matched and o.last_match == o.stamp
            if real:
                self.last_match = o.last_match
            if self.mode == SEARCH:
                self.matches = self.matches + 1 if real and o.stable else 0
            if o.target is not None and o.stable:
                self.target, self.target_stamp = o.target, o.stamp
            if self.mode == SEARCH and self.matches >= self.stable_frames:
                self.mode = TRACKING
        if self.mode == TRACKING and now - self.last_match >= self.loss_timeout:
            self.reset(now)
        if self.mode == SEARCH:
            if self.held is not None and now - self.selected_at >= self.handoff_timeout:
                self.reset(now)
            if self.held is None and feedback_ok:
                fresh = [c for c in candidates if c.id and math.isfinite(c.yaw)
                         and c.stamp >= self.minimum_stamp
                         and self.fresh(c.stamp, now, self.candidate_timeout)]
                if fresh:
                    default_rank = max(self.priorities.values(), default=0) + 1
                    self.held = min(fresh, key=lambda c: (
                        self.priorities.get(c.id, default_rank),
                        abs(wrap(c.yaw - feedback.yaw)), c.camera, c.id))
                    self.token = (self.token + 1) & 0xffffffffffffffff
                    self.selected_at = now
            return Command(SEARCH, self.held is not None and feedback_ok, self.sequence,
                           self.token, self.held.id if self.held else '',
                           wrap(self.held.yaw) if self.held else 0., self.search_pitch, True)
        valid = (self.target is not None and feedback_ok and
                 self.fresh(self.target_stamp, now, self.observation_timeout))
        return Command(TRACKING, valid, self.sequence, self.token, self.held.id,
                       0., 0., False, self.target if valid else None)
