#!/usr/bin/env python3
"""Measure motor response and set the firmware's speed-loop gains.

PUT JEFF ON A BOX SO THE WHEELS SPIN FREELY, then on the Jetson (ROS not needed,
and the ROS bridge must NOT be running because it holds the serial port):

    python3 calibrate_motors.py                 # measure and print the G command
    python3 calibrate_motors.py --save          # also store the gains in EEPROM
    python3 calibrate_motors.py --check 1500    # test the speed loop at 1500 ticks/s

It steps both wheels through raw PWM values, measures ticks/s, finds the
dead band (pwm_min) and the feed-forward slope (kff), then sends
"G <kff> <kp> <ki> <pwm_min>" to the Arduino.
"""
import argparse
import sys
import time

import serial

PWM_STEPS = [40, 60, 80, 100, 130, 160, 190, 220, 250]
MOVING_TPS = 30      # below this a wheel counts as stalled


def open_port(port, baud):
    ser = serial.Serial(port, baud, timeout=0.2)
    deadline = time.time() + 4
    while time.time() < deadline:
        line = ser.readline().decode(errors='replace').strip()
        if line.startswith('! boot'):
            print(f'Connected: {line}')
            break
    else:
        print('No boot banner seen, continuing anyway (is this firmware v3?)')
    return ser


def read_telemetry(ser, seconds, keepalive):
    """Collect (millis, l_ticks, r_ticks) for some seconds, resending the command."""
    samples = []
    end = time.time() + seconds
    next_send = 0
    while time.time() < end:
        if time.time() >= next_send:
            ser.write(keepalive.encode())
            next_send = time.time() + 0.1
        parts = ser.readline().decode(errors='replace').split()
        if len(parts) == 7 and parts[0] == 'E':
            samples.append((int(parts[1]), int(parts[2]), int(parts[3])))
    return samples


def rate(samples):
    """Average ticks/s per wheel over the samples."""
    if len(samples) < 2:
        return 0.0, 0.0
    (t0, l0, r0), (t1, l1, r1) = samples[0], samples[-1]
    dt = (t1 - t0) / 1000.0
    return (l1 - l0) / dt, (r1 - r0) / dt


def measure(ser, pwm):
    cmd = f'W {pwm} {pwm}\n'
    read_telemetry(ser, 0.7, cmd)            # let it spin up
    return rate(read_telemetry(ser, 1.0, cmd))


def fit_line(xs, ys):
    n = len(xs)
    mx, my = sum(xs) / n, sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    slope = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx
    return slope, my - slope * mx


def calibrate(ser, save):
    rows = []
    for pwm in PWM_STEPS:
        l, r = measure(ser, pwm)
        rows.append((pwm, l, r))
        print(f'  pwm {pwm:3d}:  left {l:7.0f} t/s   right {r:7.0f} t/s')
    ser.write(b'H\n')

    moving = [(p, (l + r) / 2) for p, l, r in rows if l > MOVING_TPS and r > MOVING_TPS]
    if len(moving) < 3:
        sys.exit('Wheels barely moved. Check motor power, the encoder wiring and that the robot is on a box.')
    # Firmware feed-forward is pwm = pwm_min + kff * tps, i.e. this line's x-intercept and inverse slope.
    slope, intercept = fit_line([p for p, _ in moving], [tps for _, tps in moving])   # tps per pwm
    kff = 1.0 / slope
    pwm_min = max(0, min(200, round(-intercept / slope)))
    max_tps = min(min(l, r) for p, l, r in rows if p == PWM_STEPS[-1])

    # Give the loop roughly 10% of the feed-forward as P and settle in ~0.5 s.
    kp = kff * 0.1
    ki = kff * 0.5
    worst = max(abs(l - r) / max((l + r) / 2, 1) for p, l, r in rows if p >= pwm_min)

    print()
    print(f'pwm_min      = {pwm_min}')
    print(f'kff          = {kff:.4f} pwm per tick/s')
    print(f'max speed    = {max_tps:.0f} ticks/s  -> set max_wheel_tps to about {max_tps * 0.85:.0f} in jeff.yaml')
    print(f'left/right mismatch up to {worst * 100:.0f}% (the speed loop corrects this)')
    g = f'G {round(kff * 1000)} {round(kp * 1000)} {round(ki * 1000)} {pwm_min}'
    print(f'gain command = {g}')
    if save:
        ser.write((g + '\n').encode())
        time.sleep(0.3)
        for line in ser.read_all().decode(errors='replace').splitlines():
            if line.startswith('!'):
                print(f'Arduino: {line}')
        print('Saved to EEPROM.')
    else:
        print('Run again with --save to store these gains.')


def check(ser, tps):
    print(f'Holding {tps} ticks/s on both wheels for 3 s...')
    samples = read_telemetry(ser, 3.0, f'V {tps} {tps}\n')
    ser.write(b'H\n')
    third = len(samples) // 3
    l, r = rate(samples[third:])
    print(f'  measured after spin-up: left {l:.0f}  right {r:.0f}  (target {tps})')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', default='/dev/ttyACM0')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--save', action='store_true', help='store the gains in the Arduino EEPROM')
    ap.add_argument('--check', type=int, metavar='TPS', help='only test the speed loop at this ticks/s')
    args = ap.parse_args()

    ser = open_port(args.port, args.baud)
    try:
        if args.check:
            check(ser, args.check)
        else:
            input('Wheels off the ground? Press Enter to start (Ctrl+C to abort). ')
            calibrate(ser, args.save)
    finally:
        ser.write(b'H\n')
        ser.close()


if __name__ == '__main__':
    main()
