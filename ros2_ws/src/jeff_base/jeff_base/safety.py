"""Velocity safety filter. Every motion command passes through this before the Arduino.

The firmware has its own last-resort stop; this layer is the smarter one:
it slows down near obstacles, refuses to drive forward blind, and limits
acceleration so the robot doesn't jerk.
"""
import math
from dataclasses import dataclass
from typing import Optional, Tuple


@dataclass
class SafetyConfig:
    max_linear: float = 0.20          # m/s
    max_angular: float = 1.5          # rad/s
    max_linear_accel: float = 0.4     # m/s^2 (speeding up only, braking is instant)
    max_angular_accel: float = 4.0    # rad/s^2
    stop_distance: float = 0.15       # m, no forward motion closer than this
    slow_distance: float = 0.45       # m, forward speed ramps down from here
    cmd_timeout: float = 0.5          # s
    range_timeout: float = 0.5        # s
    pan_tolerance_deg: float = 20.0   # front range only trusted when the sensor looks ahead


@dataclass
class SafetyInputs:
    linear: float
    angular: float
    cmd_age: float                    # s since the last /cmd_vel
    range_m: Optional[float]          # None = never received
    range_age: float                  # s since the last range reading
    pan_offset_deg: float             # 0 = sensor looks straight ahead
    estop: bool = False


def _clamp(x: float, limit: float) -> float:
    return max(-limit, min(limit, x))


def _ramp(target: float, current: float, max_step: float) -> float:
    """Limit how fast |speed| grows. Moving toward zero is never limited."""
    if abs(target) <= abs(current) and target * current >= 0:
        return target
    if target * current < 0:
        # Direction change: brake to zero first.
        current = 0.0
    step = target - current
    if abs(step) > max_step:
        return current + math.copysign(max_step, step)
    return target


class SafetyFilter:
    def __init__(self, config: SafetyConfig):
        self.config = config
        self.linear = 0.0
        self.angular = 0.0

    def step(self, inp: SafetyInputs, dt: float) -> Tuple[float, float, str]:
        """Return (linear, angular, reason). reason is 'ok' when nothing was limited."""
        cfg = self.config
        reason = 'ok'

        if inp.estop:
            self.linear = self.angular = 0.0
            return 0.0, 0.0, 'estop'
        if inp.cmd_age > cfg.cmd_timeout:
            self.linear = self.angular = 0.0
            return 0.0, 0.0, 'cmd_timeout'

        linear = _clamp(inp.linear, cfg.max_linear)
        angular = _clamp(inp.angular, cfg.max_angular)

        if linear > 0:
            front_known = (inp.range_m is not None
                           and inp.range_age <= cfg.range_timeout
                           and abs(inp.pan_offset_deg) <= cfg.pan_tolerance_deg)
            if not front_known:
                linear, reason = 0.0, 'front_unknown'
            elif inp.range_m <= cfg.stop_distance:
                linear, reason = 0.0, 'obstacle'
            elif inp.range_m < cfg.slow_distance:
                k = (inp.range_m - cfg.stop_distance) / (cfg.slow_distance - cfg.stop_distance)
                linear, reason = linear * k, 'slowing'

        self.linear = _ramp(linear, self.linear, cfg.max_linear_accel * dt)
        self.angular = _ramp(angular, self.angular, cfg.max_angular_accel * dt)
        return self.linear, self.angular, reason
