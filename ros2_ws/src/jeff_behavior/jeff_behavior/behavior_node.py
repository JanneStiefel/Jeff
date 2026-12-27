"""Runs one behavior at a time and turns it into /cmd_vel and servo commands.

Subscribes:  /jeff/command (String, JSON), /odom, /range, /joint_states,
             /jeff/detections (Detection2DArray), /jeff/camera_info, /jeff/safety
Publishes:   /cmd_vel (Twist), /jeff/pan_cmd, /jeff/tilt_cmd (Int32),
             /jeff/say (String), /jeff/status (String), /jeff/vision/target (String)
"""
import json
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, JointState, Range
from std_msgs.msg import Int32, String
from vision_msgs.msg import Detection2DArray

from jeff_behavior.behaviors import (
    Behavior, BehaviorConfig, Detection, GoTo, Look, WorldState, make_behavior,
)
from jeff_behavior.targets import COCO_LABELS, clean_target


class BehaviorNode(Node):
    def __init__(self):
        super().__init__('behavior')
        defaults = BehaviorConfig()
        overrides = {}
        for name, value in vars(defaults).items():
            if isinstance(value, tuple):
                overrides[name] = tuple(self.declare_parameter(name, list(value)).value)
            else:
                overrides[name] = float(self.declare_parameter(name, value).value)
        self.cfg = BehaviorConfig(**overrides)
        self.rate = self.declare_parameter('rate', 20.0).value
        self.open_vocab = self.declare_parameter('open_vocabulary', False).value
        self.detection_max_age = self.declare_parameter('detection_max_age', 0.5).value

        self.world = WorldState(t=self.now())
        self.image_size = (640, 480)
        self.detections_time = 0.0
        self.range_time = 0.0
        self.behavior: Behavior = None
        self.last_status = ''
        self.last_pan = None
        self.last_tilt = None

        self.create_subscription(String, '/jeff/command', self.on_command, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(Range, '/range', self.on_range, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_subscription(Detection2DArray, '/jeff/detections', self.on_detections, 10)
        self.create_subscription(CameraInfo, '/jeff/camera_info', self.on_camera_info, 10)
        self.create_subscription(String, '/jeff/safety', self.on_safety, 10)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pan_pub = self.create_publisher(Int32, '/jeff/pan_cmd', 10)
        self.tilt_pub = self.create_publisher(Int32, '/jeff/tilt_cmd', 10)
        self.say_pub = self.create_publisher(String, '/jeff/say', 10)
        self.status_pub = self.create_publisher(String, '/jeff/status', 10)
        self.target_pub = self.create_publisher(String, '/jeff/vision/target', 10)
        self.create_timer(1.0 / self.rate, self.tick)
        self.get_logger().info('Behavior node ready, idle.')

    def now(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    # ── inputs ────────────────────────────────────────────────────────
    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.world.x, self.world.y = p.x, p.y
        self.world.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def on_range(self, msg):
        self.world.range_m = msg.range
        self.range_time = self.now()

    def on_joints(self, msg):
        if 'pan_joint' in msg.name:
            yaw = msg.position[msg.name.index('pan_joint')]
            self.world.pan_deg = int(round(90 - math.degrees(yaw)))

    def on_safety(self, msg):
        self.world.safety_reason = msg.data

    def on_camera_info(self, msg):
        if msg.width and msg.height:
            self.image_size = (msg.width, msg.height)

    def on_detections(self, msg):
        w, h = self.image_size
        dets = []
        for d in msg.detections:
            if not d.results:
                continue
            hyp = d.results[0].hypothesis
            dets.append(Detection(
                label=hyp.class_id, score=hyp.score,
                cx=d.bbox.center.position.x / w, cy=d.bbox.center.position.y / h,
                w=d.bbox.size_x / w, h=d.bbox.size_y / h, track_id=d.id))
        self.world.detections = dets
        self.detections_time = self.now()

    def on_command(self, msg):
        try:
            cmd = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().warn(f'Bad command JSON: {msg.data}')
            return
        labels = COCO_LABELS
        if self.open_vocab and cmd.get('action') in ('goto', 'follow'):
            labels = [clean_target(str(cmd.get('target', '')))]
        behavior = make_behavior(cmd, self.cfg, labels)
        if behavior is None:
            what = cmd.get('target') or cmd.get('action')
            self.say(f"I don't know how to do that: {what}.")
            return
        self.start(behavior)

    # ── running ───────────────────────────────────────────────────────
    def start(self, behavior: Behavior):
        if isinstance(behavior, Look) and self.behavior is not None:
            # "look left" moves the head without cancelling what Jeff is doing.
            self.apply_servos(behavior.step(self.world_snapshot()))
            return
        if self.behavior is not None:
            self.get_logger().info(f'Interrupting {self.behavior.name}')
        self.world.t = self.now()
        behavior.start(self.world_snapshot())
        self.behavior = behavior
        self.get_logger().info(f'Starting {behavior.name}')
        if isinstance(behavior, GoTo):
            self.target_pub.publish(String(data=behavior.target))

    def world_snapshot(self) -> WorldState:
        now = self.now()
        self.world.t = now
        if now - self.detections_time > self.detection_max_age:
            self.world.detections = []
        if now - self.range_time > 0.5:
            self.world.range_m = None
        return self.world

    def say(self, text: str):
        self.get_logger().info(f'Jeff says: {text}')
        self.say_pub.publish(String(data=text))

    def apply_servos(self, act):
        if act.pan is not None and act.pan != self.last_pan:
            self.last_pan = act.pan
            self.pan_pub.publish(Int32(data=int(act.pan)))
        if act.tilt is not None and act.tilt != self.last_tilt:
            self.last_tilt = act.tilt
            self.tilt_pub.publish(Int32(data=int(act.tilt)))

    def tick(self):
        twist = Twist()
        if self.behavior is not None:
            act = self.behavior.step(self.world_snapshot())
            self.apply_servos(act)
            if act.say:
                self.say(act.say)
            if act.status and act.status != self.last_status:
                self.last_status = act.status
                self.status_pub.publish(String(data=f'{self.behavior.name}: {act.status}'))
            if act.done:
                result = 'done' if act.success else 'failed'
                self.get_logger().info(f'{self.behavior.name} {result}: {act.status}')
                self.status_pub.publish(String(data=f'{self.behavior.name} {result}'))
                self.behavior = None
            else:
                twist.linear.x = act.linear
                twist.angular.z = act.angular
        # Always stream, so idle means an explicit zero rather than silence.
        self.cmd_pub.publish(twist)


def main():
    rclpy.init()
    node = BehaviorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
