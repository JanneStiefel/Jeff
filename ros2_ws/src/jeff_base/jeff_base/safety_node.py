"""Filters /cmd_vel into /cmd_vel_safe. Nothing else may talk to the bridge.

Subscribes:  /cmd_vel (Twist), /range (Range), /joint_states, /jeff/estop (Bool)
Publishes:   /cmd_vel_safe (Twist) at a fixed rate, /jeff/safety (String) on change
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import JointState, Range
from std_msgs.msg import Bool, String

from jeff_base.safety import SafetyConfig, SafetyFilter, SafetyInputs


class SafetyNode(Node):
    def __init__(self):
        super().__init__('safety')
        defaults = SafetyConfig()
        cfg = SafetyConfig(**{
            name: float(self.declare_parameter(name, getattr(defaults, name)).value)
            for name in defaults.__dataclass_fields__
        })
        self.rate = self.declare_parameter('rate', 20.0).value
        self.filter = SafetyFilter(cfg)

        self.cmd = Twist()
        self.cmd_time = None
        self.range_m = None
        self.range_time = None
        self.pan_offset_deg = 0.0
        self.estop = False
        self.last_reason = None

        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(Range, '/range', self.on_range, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_subscription(Bool, '/jeff/estop', self.on_estop, 10)
        self.pub = self.create_publisher(Twist, '/cmd_vel_safe', 10)
        self.status_pub = self.create_publisher(String, '/jeff/safety', 10)
        self.create_timer(1.0 / self.rate, self.tick)

    def now(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def on_cmd(self, msg):
        self.cmd = msg
        self.cmd_time = self.now()

    def on_range(self, msg):
        self.range_m = msg.range
        self.range_time = self.now()

    def on_joints(self, msg):
        if 'pan_joint' in msg.name:
            self.pan_offset_deg = math.degrees(msg.position[msg.name.index('pan_joint')])

    def on_estop(self, msg):
        self.estop = msg.data
        self.get_logger().warn('E-STOP ' + ('ENGAGED' if msg.data else 'released'))

    def tick(self):
        now = self.now()
        inp = SafetyInputs(
            linear=self.cmd.linear.x,
            angular=self.cmd.angular.z,
            cmd_age=now - self.cmd_time if self.cmd_time is not None else float('inf'),
            range_m=self.range_m,
            range_age=now - self.range_time if self.range_time is not None else float('inf'),
            pan_offset_deg=self.pan_offset_deg,
            estop=self.estop,
        )
        linear, angular, reason = self.filter.step(inp, 1.0 / self.rate)
        out = Twist()
        out.linear.x = linear
        out.angular.z = angular
        self.pub.publish(out)
        if reason != self.last_reason:
            self.last_reason = reason
            self.status_pub.publish(String(data=reason))
            if reason not in ('ok', 'cmd_timeout', 'slowing'):
                self.get_logger().info(f'safety: {reason}')


def main():
    rclpy.init()
    node = SafetyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
