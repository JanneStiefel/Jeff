"""Robot behaviors as small state machines, free of ROS so they can be unit tested.

The behavior node calls step(world) ~20 times per second and publishes the
returned Action. Every behavior ends by returning done=True.
Conventions (ROS): linear > 0 forward, angular > 0 turns left, yaw left positive.
"""
import math
import statistics
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

from jeff_behavior.targets import COCO_LABELS


@dataclass
class Detection:
    label: str
    score: float
    cx: float          # box center, 0 = left edge, 1 = right edge
    cy: float
    w: float           # box size as a fraction of the image
    h: float
    track_id: str = ''


@dataclass
class WorldState:
    t: float                       # s
    x: float = 0.0                 # odometry, m
    y: float = 0.0
    yaw: float = 0.0               # rad
    range_m: Optional[float] = None  # ultrasonic along the pan direction, inf = clear
    pan_deg: int = 90
    detections: List[Detection] = field(default_factory=list)
    safety_reason: str = 'ok'


@dataclass
class Action:
    linear: float = 0.0
    angular: float = 0.0
    pan: Optional[int] = None
    tilt: Optional[int] = None
    say: Optional[str] = None
    done: bool = False
    success: bool = True
    status: str = ''


@dataclass
class BehaviorConfig:
    cruise_speed: float = 0.15          # m/s
    turn_speed: float = 1.2             # rad/s
    min_turn_speed: float = 0.4         # rad/s, below this the wheels stall
    turn_kp: float = 2.5
    turn_tolerance_deg: float = 3.0
    drive_tolerance: float = 0.02       # m
    camera_hfov_deg: float = 62.0
    goto_kp: float = 1.8
    goto_align_deg: float = 25.0        # full speed only when the target is within this
    arrive_size: float = 0.45           # box size fraction that counts as "arrived"
    arrive_range: float = 0.30          # m, ultrasonic on a centered target counts as arrived
    follow_size: float = 0.55
    lost_timeout: float = 0.6           # s to wait for a flickering detection
    search_speed: float = 0.6           # rad/s
    goto_timeout: float = 120.0
    explore_clear: float = 0.60         # m, full speed beyond this
    explore_turn_distance: float = 0.35 # m, stop and scan closer than this
    explore_max_time: float = 600.0
    scan_angles: Tuple[int, ...] = (170, 135, 90, 45, 10)
    scan_settle: float = 0.35           # s for the servo to arrive
    scan_dwell: float = 0.30            # s of readings per angle
    max_range: float = 4.0              # m, what "no echo" counts as
    stuck_time: float = 3.0             # s driving without moving = blocked


# Box size (largest side, fraction of image) at which Jeff is close enough.
ARRIVE_SIZE = {
    'person': 0.85, 'chair': 0.6, 'couch': 0.8, 'bed': 0.9, 'dining table': 0.8,
    'refrigerator': 0.9, 'tv': 0.5, 'potted plant': 0.55, 'dog': 0.55, 'cat': 0.5,
}


def _clamp(x: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, x))


def _turn_rate(err: float, cfg: BehaviorConfig) -> float:
    """P-controller on an angle error with a floor so the wheels don't stall."""
    w = _clamp(cfg.turn_kp * err, -cfg.turn_speed, cfg.turn_speed)
    if 0 < abs(w) < cfg.min_turn_speed:
        w = math.copysign(cfg.min_turn_speed, w)
    return w


def _range_or_max(r: Optional[float], cfg: BehaviorConfig) -> Optional[float]:
    if r is None:
        return None
    return cfg.max_range if math.isinf(r) else r


class YawTracker:
    """Accumulates yaw across the +-pi wrap so 360 degree turns can be measured."""

    def __init__(self, yaw: float):
        self.last = yaw
        self.total = 0.0

    def update(self, yaw: float) -> float:
        self.total += math.atan2(math.sin(yaw - self.last), math.cos(yaw - self.last))
        self.last = yaw
        return self.total


class StuckDetector:
    """Flags when forward motion is commanded but odometry doesn't move."""

    def __init__(self, cfg: BehaviorConfig):
        self.cfg = cfg
        self.since: Optional[float] = None
        self.origin = (0.0, 0.0)

    def update(self, s: WorldState, commanded_linear: float) -> bool:
        if commanded_linear <= 0.02:
            self.since = None
            return False
        if self.since is None or math.hypot(s.x - self.origin[0], s.y - self.origin[1]) > 0.03:
            self.since = s.t
            self.origin = (s.x, s.y)
            return False
        return s.t - self.since > self.cfg.stuck_time


class Behavior:
    name = 'behavior'

    def __init__(self, cfg: BehaviorConfig):
        self.cfg = cfg

    def start(self, s: WorldState) -> None:
        pass

    def step(self, s: WorldState) -> Action:
        return Action(done=True)


class Stop(Behavior):
    name = 'stop'

    def step(self, s):
        return Action(done=True, status='stopped')


class Look(Behavior):
    name = 'look'

    def __init__(self, cfg, pan: int = 90, tilt: int = 90):
        super().__init__(cfg)
        self.pan, self.tilt = int(pan), int(tilt)

    def step(self, s):
        return Action(pan=self.pan, tilt=self.tilt, done=True, status=f'looking pan={self.pan} tilt={self.tilt}')


class DriveDistance(Behavior):
    name = 'drive'

    def __init__(self, cfg, distance: float):
        super().__init__(cfg)
        self.distance = distance

    def start(self, s):
        self.x0, self.y0, self.t0 = s.x, s.y, s.t
        self.timeout = abs(self.distance) / 0.05 + 3.0
        self.stuck = StuckDetector(self.cfg)

    def step(self, s):
        traveled = math.hypot(s.x - self.x0, s.y - self.y0)
        remaining = abs(self.distance) - traveled
        if remaining <= self.cfg.drive_tolerance:
            return Action(done=True, status=f'drove {traveled:.2f} m')
        if s.t - self.t0 > self.timeout:
            return Action(done=True, success=False, say="I couldn't finish that drive.",
                          status='drive timeout')
        speed = _clamp(remaining * 1.5, 0.05, self.cfg.cruise_speed)
        linear = math.copysign(speed, self.distance)
        if self.stuck.update(s, linear):
            return Action(done=True, success=False, say='Something is in the way.',
                          status='blocked')
        return Action(linear=linear, pan=90, status=f'driving, {remaining:.2f} m left')


class Turn(Behavior):
    name = 'turn'

    def __init__(self, cfg, angle_deg: float):
        super().__init__(cfg)
        self.target = math.radians(angle_deg)

    def start(self, s):
        self.yaw = YawTracker(s.yaw)
        self.t0 = s.t
        self.timeout = abs(self.target) / self.cfg.min_turn_speed + 3.0

    def step(self, s):
        err = self.target - self.yaw.update(s.yaw)
        if abs(err) < math.radians(self.cfg.turn_tolerance_deg):
            return Action(done=True, status=f'turned {math.degrees(self.yaw.total):.0f} deg')
        if s.t - self.t0 > self.timeout:
            return Action(done=True, success=False, status='turn timeout')
        return Action(angular=_turn_rate(err, self.cfg), status=f'turning, {math.degrees(err):.0f} deg left')


class Scan(Behavior):
    """Sweep the pan servo, take the median range at each angle."""
    name = 'scan'

    def __init__(self, cfg, announce: bool = True):
        super().__init__(cfg)
        self.announce = announce
        self.results: List[Tuple[float, float]] = []   # (yaw offset rad, distance m)

    def start(self, s):
        self.index = 0
        self.phase_start = s.t
        self.samples: List[float] = []
        self.results = []

    def best(self) -> Tuple[float, float]:
        """Most open direction; near-ties prefer the one closest to straight ahead."""
        top = max(d for _, d in self.results)
        candidates = [r for r in self.results if r[1] >= top * 0.85]
        return min(candidates, key=lambda r: abs(r[0]))

    def step(self, s):
        angles = self.cfg.scan_angles
        if self.index >= len(angles):
            if not self.results:
                return Action(pan=90, done=True, success=False, status='scan: no readings')
            yaw, dist = self.best()
            side = 'ahead' if abs(yaw) < math.radians(20) else ('left' if yaw > 0 else 'right')
            say = f'Most open is {side}, about {dist:.1f} meters.' if self.announce else None
            return Action(pan=90, done=True, say=say, status='scan: ' + ', '.join(
                f'{math.degrees(y):+.0f}°={d:.2f}m' for y, d in self.results))

        pan = angles[self.index]
        elapsed = s.t - self.phase_start
        if elapsed >= self.cfg.scan_settle:
            r = _range_or_max(s.range_m, self.cfg)
            if r is not None and abs(s.pan_deg - pan) <= 3:
                self.samples.append(r)
        if elapsed >= self.cfg.scan_settle + self.cfg.scan_dwell:
            if self.samples:
                self.results.append((math.radians(90 - pan), statistics.median(self.samples)))
            self.index += 1
            self.phase_start = s.t
            self.samples = []
        return Action(pan=pan, status=f'scanning {self.index + 1}/{len(angles)}')


class Explore(Behavior):
    """Drive while clear; when blocked, scan and turn toward the most open side."""
    name = 'explore'

    def start(self, s):
        self.t0 = s.t
        self.stuck = StuckDetector(self.cfg)
        self._cruise()

    def _cruise(self):
        self.state = 'cruise'
        self.sub: Optional[Behavior] = None

    def _begin(self, sub: Behavior, s: WorldState, state: str):
        self.state = state
        self.sub = sub
        sub.start(s)

    def step(self, s):
        cfg = self.cfg
        if s.t - self.t0 > cfg.explore_max_time:
            return Action(done=True, say='Done exploring.', status='explore finished')

        if self.state == 'cruise':
            r = _range_or_max(s.range_m, cfg)
            blocked = (r is not None and r < cfg.explore_turn_distance) or s.safety_reason == 'obstacle'
            if s.pan_deg != 90:
                return Action(pan=90, status='explore: centering sensor')
            if blocked or self.stuck.update(s, cfg.cruise_speed):
                self.stuck = StuckDetector(cfg)
                self._begin(Scan(cfg, announce=False), s, 'scan')
                return Action(pan=90, status='explore: blocked, scanning')
            if r is None:
                return Action(pan=90, status='explore: waiting for range')
            k = _clamp((r - cfg.explore_turn_distance) / (cfg.explore_clear - cfg.explore_turn_distance), 0.3, 1.0)
            return Action(linear=cfg.cruise_speed * k, pan=90, status=f'explore: cruising, {r:.2f} m clear')

        act = self.sub.step(s)
        if not act.done:
            act.status = f'explore: {act.status}'
            return act

        if self.state == 'scan':
            if not self.sub.results:
                self._begin(Turn(cfg, 180), s, 'turn')
            else:
                yaw, dist = self.sub.best()
                angle = 180 if dist < cfg.explore_turn_distance else math.degrees(yaw)
                if abs(angle) < 10:
                    angle = 30  # blocked straight ahead but scan says ahead is best: nudge
                self._begin(Turn(cfg, angle), s, 'turn')
            return Action(pan=90, status='explore: turning to open space')

        self._cruise()
        return Action(pan=90, status='explore: cruising')


class GoTo(Behavior):
    """Visual servoing toward a detected object. With follow=True it never finishes on arrival."""
    name = 'goto'

    def __init__(self, cfg, target: str, follow: bool = False):
        super().__init__(cfg)
        self.target = target
        self.follow = follow
        if follow:
            self.name = 'follow'

    def start(self, s):
        self.t0 = s.t
        self.last_seen: Optional[float] = None
        self.err = 0.0
        self.lock_id = ''
        self.search: Optional[YawTracker] = None
        self.stuck = StuckDetector(self.cfg)
        self.announced = False

    def _pick(self, s: WorldState) -> Optional[Detection]:
        candidates = [d for d in s.detections if d.label == self.target]
        if not candidates:
            return None
        if self.lock_id:
            for d in candidates:
                if d.track_id == self.lock_id:
                    return d
        return max(candidates, key=lambda d: d.score * d.w * d.h)

    def step(self, s):
        cfg = self.cfg
        say = None
        if not self.announced:
            self.announced = True
            say = f'Following the {self.target}.' if self.follow else f'Going to the {self.target}.'

        if s.t - self.t0 > cfg.goto_timeout and not self.follow:
            return Action(done=True, success=False, say=f"I couldn't get to the {self.target}.",
                          status='goto timeout')

        det = self._pick(s)
        if det is None:
            return self._lost(s, say)

        recently = self.last_seen is not None and s.t - self.last_seen < cfg.lost_timeout
        self.last_seen = s.t
        self.search = None
        self.lock_id = det.track_id
        raw_err = (det.cx - 0.5) * math.radians(cfg.camera_hfov_deg)   # > 0: target is right
        self.err = 0.6 * self.err + 0.4 * raw_err if recently else raw_err

        size = max(det.w, det.h)
        arrive_size = cfg.follow_size if self.follow else ARRIVE_SIZE.get(self.target, cfg.arrive_size)
        r = _range_or_max(s.range_m, cfg)
        centered = abs(self.err) < math.radians(10) and s.pan_deg == 90
        close_by_range = centered and r is not None and r < cfg.arrive_range
        angular = _turn_rate(-self.err, cfg) if abs(self.err) > math.radians(2) else 0.0

        if size >= arrive_size or close_by_range:
            if not self.follow:
                return Action(done=True, say=f"I've reached the {self.target}.", status='arrived')
            return Action(angular=angular, pan=90, say=say, status=f'following, close ({size:.2f})')

        align = max(0.0, 1.0 - abs(self.err) / math.radians(cfg.goto_align_deg))
        approach = _clamp((arrive_size - size) / arrive_size * 2.0, 0.3, 1.0)
        linear = cfg.cruise_speed * align * approach
        if self.stuck.update(s, linear):
            if self.follow:
                self.stuck = StuckDetector(cfg)
            else:
                return Action(done=True, success=False, say='Something is blocking my way.',
                              status='blocked')
        return Action(linear=linear, angular=angular, pan=90, say=say,
                      status=f'{self.name} {self.target}: err={math.degrees(self.err):+.0f}° size={size:.2f}')

    def _lost(self, s: WorldState, say: Optional[str]) -> Action:
        cfg = self.cfg
        if self.last_seen is not None and s.t - self.last_seen < cfg.lost_timeout:
            return Action(pan=90, say=say, status=f'{self.name}: target flickered, holding')
        if self.search is None:
            self.search = YawTracker(s.yaw)
        turned = abs(self.search.update(s.yaw))
        if turned > 2 * math.pi:
            return Action(done=True, success=False, say=f"I can't find the {self.target}.",
                          status='search exhausted')
        # Turn toward where it was last seen; if never seen, turn left.
        direction = -1.0 if (self.last_seen is not None and self.err > 0) else 1.0
        return Action(angular=direction * cfg.search_speed, pan=90, say=say,
                      status=f'{self.name}: searching ({math.degrees(turned):.0f}°)')


def make_behavior(cmd: Dict, cfg: BehaviorConfig, labels=COCO_LABELS) -> Optional[Behavior]:
    """Build a behavior from a parser command dict. Returns None if it's invalid."""
    from jeff_behavior.targets import canonical_label

    action = cmd.get('action')
    try:
        if action == 'stop':
            return Stop(cfg)
        if action == 'drive':
            return DriveDistance(cfg, float(cmd.get('distance', 0.3)))
        if action == 'turn':
            return Turn(cfg, float(cmd.get('angle', 90)))
        if action == 'scan':
            return Scan(cfg)
        if action == 'explore':
            return Explore(cfg)
        if action == 'look':
            return Look(cfg, int(cmd.get('pan', 90)), int(cmd.get('tilt', 90)))
        if action in ('goto', 'follow'):
            label = canonical_label(str(cmd.get('target', '')), labels)
            if label is None:
                return None
            return GoTo(cfg, label, follow=(action == 'follow'))
    except (TypeError, ValueError):
        return None
    return None
