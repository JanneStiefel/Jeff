"""Line protocol between the Jetson and the Arduino_JEFF_v3 firmware.

See the header of firmware/Arduino_JEFF_v3/Arduino_JEFF_v3.ino for the full spec.
"""
from dataclasses import dataclass
from typing import Optional

FLAG_WATCHDOG = 0x01
FLAG_SAFETY = 0x02
FLAG_RAW = 0x04
NO_ECHO_CM = 999


@dataclass
class Telemetry:
    millis: int
    left_ticks: int
    right_ticks: int
    distance_cm: int
    pan_deg: int
    flags: int

    @property
    def watchdog(self) -> bool:
        return bool(self.flags & FLAG_WATCHDOG)

    @property
    def safety_stop(self) -> bool:
        return bool(self.flags & FLAG_SAFETY)

    @property
    def raw_mode(self) -> bool:
        return bool(self.flags & FLAG_RAW)

    @property
    def distance_m(self) -> float:
        """Distance in meters, +inf when nothing echoed back."""
        if self.distance_cm >= NO_ECHO_CM:
            return float('inf')
        return self.distance_cm / 100.0


def parse_telemetry(line: str) -> Optional[Telemetry]:
    """Parse an 'E ...' line, or return None for anything else."""
    parts = line.strip().split()
    if len(parts) != 7 or parts[0] != 'E':
        return None
    try:
        values = [int(p) for p in parts[1:]]
    except ValueError:
        return None
    return Telemetry(*values)


def parse_message(line: str) -> Optional[str]:
    """Return the text of a '! ...' line, or None."""
    line = line.strip()
    if line.startswith('!'):
        return line[1:].strip()
    return None


def speed_command(left_tps: float, right_tps: float) -> str:
    return f'V {int(round(left_tps))} {int(round(right_tps))}\n'


def pwm_command(left_pwm: int, right_pwm: int) -> str:
    left_pwm = max(-255, min(255, int(left_pwm)))
    right_pwm = max(-255, min(255, int(right_pwm)))
    return f'W {left_pwm} {right_pwm}\n'


def pan_command(deg: int) -> str:
    return f'P {max(0, min(180, int(deg)))}\n'


def tilt_command(deg: int) -> str:
    return f'T {max(0, min(180, int(deg)))}\n'


def safety_distance_command(cm: int) -> str:
    return f'L {max(5, min(100, int(cm)))}\n'


def gains_command(kff: float, kp: float, ki: float, pwm_min: int) -> str:
    return f'G {int(round(kff * 1000))} {int(round(kp * 1000))} {int(round(ki * 1000))} {int(pwm_min)}\n'


HALT = 'H\n'
KEEPALIVE = 'K\n'
QUERY_GAINS = 'Q\n'
