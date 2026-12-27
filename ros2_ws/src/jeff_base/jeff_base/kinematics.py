"""Differential-drive math: twist <-> wheel speeds and encoder odometry."""
import math
from dataclasses import dataclass
from typing import Optional, Tuple


def ticks_per_meter_from_spin(ticks_per_180: float, wheel_base: float) -> float:
    """Derive encoder resolution from a known in-place spin.

    Spinning 180 degrees moves each wheel along a half circle of diameter
    wheel_base, i.e. pi * wheel_base / 2 meters.
    """
    return ticks_per_180 / (math.pi * wheel_base / 2.0)


def twist_to_wheel_tps(linear: float, angular: float, wheel_base: float,
                       ticks_per_meter: float) -> Tuple[float, float]:
    """Return (left, right) wheel targets in ticks/s. angular > 0 turns left."""
    left = (linear - angular * wheel_base / 2.0) * ticks_per_meter
    right = (linear + angular * wheel_base / 2.0) * ticks_per_meter
    return left, right


def scale_to_limit(left: float, right: float, limit: float) -> Tuple[float, float]:
    """Scale both wheels down together so neither exceeds limit (keeps the curve)."""
    peak = max(abs(left), abs(right))
    if peak <= limit or peak == 0:
        return left, right
    k = limit / peak
    return left * k, right * k


def normalize_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def yaw_to_quaternion(yaw: float) -> Tuple[float, float, float, float]:
    """(x, y, z, w) for a rotation about z."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


@dataclass
class Pose2D:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    linear: float = 0.0
    angular: float = 0.0


class DiffDriveOdometry:
    """Integrates cumulative signed encoder ticks into a 2D pose."""

    def __init__(self, wheel_base: float, ticks_per_meter: float):
        self.wheel_base = wheel_base
        self.ticks_per_meter = ticks_per_meter
        self.pose = Pose2D()
        self._last: Optional[Tuple[int, int, int]] = None

    def reset(self) -> None:
        self.pose = Pose2D()
        self._last = None

    def update(self, left_ticks: int, right_ticks: int, millis: int) -> Pose2D:
        if self._last is None or millis < self._last[2]:
            # First sample, or the Arduino rebooted (millis went backwards):
            # take it as the new reference without moving the pose.
            self._last = (left_ticks, right_ticks, millis)
            return self.pose

        last_l, last_r, last_ms = self._last
        self._last = (left_ticks, right_ticks, millis)
        dl = (left_ticks - last_l) / self.ticks_per_meter
        dr = (right_ticks - last_r) / self.ticks_per_meter
        dt = (millis - last_ms) / 1000.0

        ds = (dl + dr) / 2.0
        dyaw = (dr - dl) / self.wheel_base
        mid_yaw = self.pose.yaw + dyaw / 2.0
        self.pose.x += ds * math.cos(mid_yaw)
        self.pose.y += ds * math.sin(mid_yaw)
        self.pose.yaw = normalize_angle(self.pose.yaw + dyaw)
        if dt > 0:
            self.pose.linear = ds / dt
            self.pose.angular = dyaw / dt
        return self.pose


def pan_servo_to_yaw(pan_deg: float) -> float:
    """Servo angle (0 = full left, 90 = ahead) to yaw in radians (left positive)."""
    return math.radians(90.0 - pan_deg)


def yaw_to_pan_servo(yaw: float) -> int:
    return int(round(max(0.0, min(180.0, 90.0 - math.degrees(yaw)))))
