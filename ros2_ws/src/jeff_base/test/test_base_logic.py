import math

from jeff_base.kinematics import (
    DiffDriveOdometry, pan_servo_to_yaw, scale_to_limit, ticks_per_meter_from_spin,
    twist_to_wheel_tps, yaw_to_pan_servo,
)
from jeff_base.protocol import parse_message, parse_telemetry, speed_command
from jeff_base.safety import SafetyConfig, SafetyFilter, SafetyInputs

WHEEL_BASE = 0.15
TPM = ticks_per_meter_from_spin(2200, WHEEL_BASE)


def test_parse_telemetry():
    t = parse_telemetry('E 1234 -10 20 999 90 3\r\n')
    assert (t.millis, t.left_ticks, t.right_ticks, t.pan_deg) == (1234, -10, 20, 90)
    assert t.watchdog and t.safety_stop and not t.raw_mode
    assert math.isinf(t.distance_m)
    assert parse_telemetry('E 1 2 3') is None
    assert parse_telemetry('E a b c d e f') is None
    assert parse_telemetry('! boot jeff_fw_v3') is None
    assert parse_message('! boot jeff_fw_v3') == 'boot jeff_fw_v3'


def test_speed_command():
    assert speed_command(100.4, -99.6) == 'V 100 -100\n'


def test_spin_calibration_round_trip():
    # A 180 degree spin in place must come out as exactly 2200 ticks per wheel.
    left, right = twist_to_wheel_tps(0.0, math.pi, WHEEL_BASE, TPM)
    assert abs(right - 2200) < 1e-6 and abs(left + 2200) < 1e-6


def test_scale_to_limit_keeps_ratio():
    l, r = scale_to_limit(4000, 2000, 3000)
    assert (l, r) == (3000, 1500)


def test_odometry_straight_and_turn():
    odom = DiffDriveOdometry(WHEEL_BASE, TPM)
    odom.update(0, 0, 0)
    odom.update(int(TPM), int(TPM), 1000)
    assert abs(odom.pose.x - 1.0) < 0.01 and abs(odom.pose.y) < 1e-6
    odom.update(int(TPM) - 1100, int(TPM) + 1100, 2000)   # 90 deg left
    assert abs(math.degrees(odom.pose.yaw) - 90) < 0.5


def test_odometry_ignores_arduino_reboot():
    odom = DiffDriveOdometry(WHEEL_BASE, TPM)
    odom.update(5000, 5000, 10_000)
    odom.update(0, 0, 50)    # millis went backwards: new reference, no jump
    assert odom.pose.x == 0.0
    odom.update(int(TPM / 2), int(TPM / 2), 1050)
    assert abs(odom.pose.x - 0.5) < 0.01


def test_pan_conversions():
    assert pan_servo_to_yaw(90) == 0
    assert pan_servo_to_yaw(0) > 0          # servo 0 = full left = positive yaw
    assert yaw_to_pan_servo(math.radians(45)) == 45


def _inputs(**kw):
    base = dict(linear=0.2, angular=0.0, cmd_age=0.0, range_m=2.0, range_age=0.0, pan_offset_deg=0.0)
    base.update(kw)
    return SafetyInputs(**base)


def _settle(f, inp, steps=40):
    out = None
    for _ in range(steps):
        out = f.step(inp, 0.05)
    return out


def test_safety_rules():
    cfg = SafetyConfig()
    assert _settle(SafetyFilter(cfg), _inputs())[0] == cfg.max_linear
    assert _settle(SafetyFilter(cfg), _inputs(range_m=0.1))[:3] == (0.0, 0.0, 'obstacle')
    assert _settle(SafetyFilter(cfg), _inputs(range_m=None))[2] == 'front_unknown'
    assert _settle(SafetyFilter(cfg), _inputs(pan_offset_deg=60))[2] == 'front_unknown'
    assert _settle(SafetyFilter(cfg), _inputs(range_age=2.0))[2] == 'front_unknown'
    assert _settle(SafetyFilter(cfg), _inputs(cmd_age=1.0))[2] == 'cmd_timeout'
    assert _settle(SafetyFilter(cfg), _inputs(estop=True))[2] == 'estop'
    slow = _settle(SafetyFilter(cfg), _inputs(range_m=0.3))
    assert 0 < slow[0] < cfg.max_linear and slow[2] == 'slowing'
    # Backing away and turning are allowed right next to an obstacle.
    assert _settle(SafetyFilter(cfg), _inputs(linear=-0.1, range_m=0.05))[0] == -0.1
    assert _settle(SafetyFilter(cfg), _inputs(linear=0, angular=1.0, range_m=0.05))[1] == 1.0


def test_safety_ramps_up_but_brakes_instantly():
    cfg = SafetyConfig()
    f = SafetyFilter(cfg)
    first = f.step(_inputs(), 0.05)[0]
    assert abs(first - cfg.max_linear_accel * 0.05) < 1e-9
    _settle(f, _inputs())
    assert f.step(_inputs(range_m=0.1), 0.05)[0] == 0.0
