"""Closed-loop tests: behaviors drive a tiny simulated robot."""
import math

from jeff_behavior.behaviors import (
    BehaviorConfig, Detection, DriveDistance, Explore, GoTo, Scan, Turn, WorldState,
    make_behavior,
)

DT = 0.05


class SimRobot:
    """Unicycle robot in a square room with an optional object to drive to."""

    def __init__(self, room=3.0, obj=None):
        self.x = self.y = self.yaw = 0.0
        self.t = 0.0
        self.pan = 90
        self.room = room
        self.obj = obj          # (x, y) of a target object
        self.hfov = math.radians(62)

    def range_along(self, heading):
        # Distance to the square walls at +-room/2 along heading.
        best = float('inf')
        c, s = math.cos(heading), math.sin(heading)
        half = self.room / 2
        for wall, comp, pos in ((half, c, self.x), (-half, c, self.x), (half, s, self.y), (-half, s, self.y)):
            if comp != 0:
                d = (wall - pos) / comp
                if d > 0:
                    best = min(best, d)
        return best

    def world(self):
        heading = self.yaw + math.radians(90 - self.pan)
        dets = []
        if self.obj:
            dx, dy = self.obj[0] - self.x, self.obj[1] - self.y
            dist = math.hypot(dx, dy)
            bearing = math.atan2(math.sin(math.atan2(dy, dx) - self.yaw), math.cos(math.atan2(dy, dx) - self.yaw))
            if abs(bearing) < self.hfov / 2 and dist > 0.05:
                size = min(1.0, 0.15 / dist)
                dets.append(Detection('chair', 0.9, 0.5 - bearing / self.hfov, 0.5, size, size, '1'))
        return WorldState(t=self.t, x=self.x, y=self.y, yaw=self.yaw,
                          range_m=self.range_along(heading), pan_deg=self.pan, detections=dets)

    def apply(self, act):
        if act.pan is not None:
            self.pan = act.pan
        self.yaw = math.atan2(math.sin(self.yaw + act.angular * DT), math.cos(self.yaw + act.angular * DT))
        self.x += act.linear * math.cos(self.yaw) * DT
        self.y += act.linear * math.sin(self.yaw) * DT
        self.t += DT


def run(behavior, robot, max_s=60):
    behavior.start(robot.world())
    for _ in range(int(max_s / DT)):
        act = behavior.step(robot.world())
        if act.done:
            return act
        robot.apply(act)
    return None


def test_drive_distance():
    robot = SimRobot(room=10)
    act = run(DriveDistance(BehaviorConfig(), 0.5), robot)
    assert act and act.success
    assert abs(robot.x - 0.5) < 0.03


def test_drive_backward():
    robot = SimRobot(room=10)
    act = run(DriveDistance(BehaviorConfig(), -0.4), robot)
    assert act and act.success
    assert abs(robot.x + 0.4) < 0.03


def test_turn_left_and_full_spin():
    robot = SimRobot()
    assert run(Turn(BehaviorConfig(), 90), robot).success
    assert abs(math.degrees(robot.yaw) - 90) < 4
    robot = SimRobot()
    assert run(Turn(BehaviorConfig(), -360), robot).success
    assert abs(math.degrees(robot.yaw)) < 4


def test_scan_finds_open_side():
    robot = SimRobot(room=3.0)
    robot.y = 1.2           # close to the left wall, open to the right
    scan = Scan(BehaviorConfig())
    act = run(scan, robot)
    assert act and act.success
    yaw, dist = scan.best()
    assert yaw < 0          # right is the open side
    assert act.pan == 90


def test_goto_reaches_object_off_to_the_side():
    robot = SimRobot(room=10, obj=(2.0, 0.6))
    act = run(GoTo(BehaviorConfig(), 'chair'), robot)
    assert act and act.success, act
    assert math.hypot(robot.x - 2.0, robot.y - 0.6) < 0.5


def test_goto_searches_when_target_behind():
    robot = SimRobot(room=10, obj=(-1.5, 0.0))
    act = run(GoTo(BehaviorConfig(), 'chair'), robot)
    assert act and act.success, act


def test_goto_gives_up_when_nothing_there():
    robot = SimRobot(room=10)
    act = run(GoTo(BehaviorConfig(), 'chair'), robot)
    assert act and not act.success
    assert 'find' in act.say


def test_explore_stays_inside_room():
    cfg = BehaviorConfig(explore_max_time=60)
    robot = SimRobot(room=2.0)
    explore = Explore(cfg)
    explore.start(robot.world())
    closest = float('inf')
    for _ in range(int(60 / DT)):
        act = explore.step(robot.world())
        if act.done:
            break
        robot.apply(act)
        closest = min(closest, 1.0 - abs(robot.x), 1.0 - abs(robot.y))
    assert closest > 0.1


def test_make_behavior():
    cfg = BehaviorConfig()
    assert isinstance(make_behavior({'action': 'goto', 'target': 'sofa'}, cfg), GoTo)
    assert make_behavior({'action': 'goto', 'target': 'kitchen'}, cfg) is None
    assert make_behavior({'action': 'drive', 'distance': 'x'}, cfg) is None
    assert make_behavior({'action': 'dance'}, cfg) is None
