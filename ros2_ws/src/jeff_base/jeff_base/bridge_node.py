"""ROS 2 <-> Arduino_JEFF_v3 serial bridge.

Subscribes:  /cmd_vel_safe (Twist), /jeff/pan_cmd (Int32), /jeff/tilt_cmd (Int32)
Publishes:   /odom (Odometry) + TF odom->base_link, /range (Range),
             /joint_states (pan/tilt), /jeff/base_status (String)
"""
import math
import threading
import time

import rclpy
import serial
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState, Range
from std_msgs.msg import Int32, String
from tf2_ros import TransformBroadcaster

from jeff_base import protocol
from jeff_base.kinematics import (
    DiffDriveOdometry, pan_servo_to_yaw, scale_to_limit, ticks_per_meter_from_spin,
    twist_to_wheel_tps, yaw_to_quaternion,
)


class ArduinoBridge(Node):
    def __init__(self):
        super().__init__('arduino_bridge')
        self.port = self.declare_parameter('port', '/dev/ttyACM0').value
        self.baud = self.declare_parameter('baud', 115200).value
        self.wheel_base = self.declare_parameter('wheel_base', 0.15).value
        ticks_per_180 = self.declare_parameter('ticks_per_180_spin', 2200.0).value
        tpm = self.declare_parameter('ticks_per_meter', 0.0).value
        self.max_wheel_tps = self.declare_parameter('max_wheel_tps', 4000.0).value
        self.safety_cm = self.declare_parameter('firmware_safety_cm', 12).value
        self.publish_tf = self.declare_parameter('publish_tf', True).value
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        self.range_frame = self.declare_parameter('range_frame', 'ultrasonic_link').value
        self.send_rate = self.declare_parameter('send_rate', 20.0).value

        self.ticks_per_meter = tpm if tpm > 0 else ticks_per_meter_from_spin(ticks_per_180, self.wheel_base)
        self.get_logger().info(
            f'wheel_base={self.wheel_base:.3f} m, ticks_per_meter={self.ticks_per_meter:.0f}')
        self.odom = DiffDriveOdometry(self.wheel_base, self.ticks_per_meter)

        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.range_pub = self.create_publisher(Range, '/range', 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.status_pub = self.create_publisher(String, '/jeff/base_status', 10)
        self.tf = TransformBroadcaster(self) if self.publish_tf else None

        self.create_subscription(Twist, '/cmd_vel_safe', self.on_cmd_vel, 10)
        self.create_subscription(Int32, '/jeff/pan_cmd', self.on_pan, 10)
        self.create_subscription(Int32, '/jeff/tilt_cmd', self.on_tilt, 10)

        self.lock = threading.Lock()
        self.serial = None
        self.wheels = (0.0, 0.0)
        self.last_cmd_time = 0.0
        self.tilt_deg = 90
        self.last_flags = None
        self.pending = []          # lines to send from the send timer

        self.running = True
        self.reader = threading.Thread(target=self.read_loop, daemon=True)
        self.reader.start()
        self.create_timer(1.0 / self.send_rate, self.send_tick)

    # ── serial ────────────────────────────────────────────────────────
    def open_serial(self):
        try:
            ser = serial.Serial(self.port, self.baud, timeout=0.2)
        except serial.SerialException as e:
            self.get_logger().warn(f'Cannot open {self.port}: {e}', throttle_duration_sec=5.0)
            return None
        # Opening the port resets an Uno; wait for the boot banner.
        deadline = time.time() + 4.0
        while time.time() < deadline:
            line = ser.readline().decode(errors='replace').strip()
            if line.startswith('! boot'):
                break
        self.get_logger().info(f'Connected to Arduino on {self.port}')
        ser.write(protocol.safety_distance_command(self.safety_cm).encode())
        return ser

    def write(self, line: str):
        with self.lock:
            ser = self.serial
        if ser is None:
            return
        try:
            ser.write(line.encode())
        except serial.SerialException as e:
            self.get_logger().error(f'Serial write failed: {e}')
            self.drop_serial()

    def drop_serial(self):
        with self.lock:
            ser, self.serial = self.serial, None
        if ser is not None:
            try:
                ser.close()
            except serial.SerialException:
                pass

    def read_loop(self):
        while self.running:
            with self.lock:
                ser = self.serial
            if ser is None:
                ser = self.open_serial()
                if ser is None:
                    time.sleep(1.0)
                    continue
                with self.lock:
                    self.serial = ser
                self.odom.reset()
            try:
                line = ser.readline().decode(errors='replace')
            except (serial.SerialException, OSError) as e:
                self.get_logger().error(f'Serial read failed: {e}')
                self.drop_serial()
                continue
            if not line:
                continue
            telemetry = protocol.parse_telemetry(line)
            if telemetry is not None:
                self.on_telemetry(telemetry)
                continue
            msg = protocol.parse_message(line)
            if msg is not None:
                self.get_logger().info(f'Arduino: {msg}')

    # ── outgoing ──────────────────────────────────────────────────────
    def on_cmd_vel(self, msg: Twist):
        left, right = twist_to_wheel_tps(msg.linear.x, msg.angular.z, self.wheel_base, self.ticks_per_meter)
        self.wheels = scale_to_limit(left, right, self.max_wheel_tps)
        self.last_cmd_time = time.time()

    def on_pan(self, msg: Int32):
        self.pending.append(protocol.pan_command(msg.data))

    def on_tilt(self, msg: Int32):
        self.tilt_deg = max(0, min(180, msg.data))
        self.pending.append(protocol.tilt_command(msg.data))

    def send_tick(self):
        while self.pending:
            self.write(self.pending.pop(0))
        # The safety node streams /cmd_vel_safe; if it goes silent, stop.
        if time.time() - self.last_cmd_time > 0.5:
            self.wheels = (0.0, 0.0)
        self.write(protocol.speed_command(*self.wheels))

    # ── incoming ──────────────────────────────────────────────────────
    def on_telemetry(self, t: protocol.Telemetry):
        now = self.get_clock().now().to_msg()
        pose = self.odom.update(t.left_ticks, t.right_ticks, t.millis)
        q = yaw_to_quaternion(pose.yaw)

        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = pose.x
        odom.pose.pose.position.y = pose.y
        odom.pose.pose.orientation.x, odom.pose.pose.orientation.y = q[0], q[1]
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = q[2], q[3]
        odom.twist.twist.linear.x = pose.linear
        odom.twist.twist.angular.z = pose.angular
        for i, var in ((0, 0.01), (7, 0.01), (35, 0.05)):
            odom.pose.covariance[i] = var
            odom.twist.covariance[i] = var
        self.odom_pub.publish(odom)

        if self.tf is not None:
            tf = TransformStamped()
            tf.header.stamp = now
            tf.header.frame_id = self.odom_frame
            tf.child_frame_id = self.base_frame
            tf.transform.translation.x = pose.x
            tf.transform.translation.y = pose.y
            tf.transform.rotation.x, tf.transform.rotation.y = q[0], q[1]
            tf.transform.rotation.z, tf.transform.rotation.w = q[2], q[3]
            self.tf.sendTransform(tf)

        rng = Range()
        rng.header.stamp = now
        rng.header.frame_id = self.range_frame
        rng.radiation_type = Range.ULTRASOUND
        rng.field_of_view = math.radians(30)
        rng.min_range = 0.02
        rng.max_range = 4.0
        rng.range = t.distance_m
        self.range_pub.publish(rng)

        js = JointState()
        js.header.stamp = now
        js.name = ['pan_joint', 'tilt_joint']
        js.position = [pan_servo_to_yaw(t.pan_deg), math.radians(90 - self.tilt_deg)]
        self.joint_pub.publish(js)

        if t.flags != self.last_flags:
            self.last_flags = t.flags
            parts = [name for name, on in (('watchdog', t.watchdog), ('firmware_safety_stop', t.safety_stop),
                                           ('raw_pwm', t.raw_mode)) if on]
            self.status_pub.publish(String(data=','.join(parts) or 'ok'))

    def destroy_node(self):
        self.running = False
        self.write(protocol.HALT)
        self.drop_serial()
        super().destroy_node()


def main():
    rclpy.init()
    node = ArduinoBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
