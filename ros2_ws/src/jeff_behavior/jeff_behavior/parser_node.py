"""Text -> command. Typed text today, speech-to-text later, same topic.

Subscribes:  /jeff/text (String)
Publishes:   /jeff/command (String, JSON), /jeff/say (String) when not understood
"""
import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from jeff_behavior.parser import parse


class ParserNode(Node):
    def __init__(self):
        super().__init__('command_parser')
        self.create_subscription(String, '/jeff/text', self.on_text, 10)
        self.cmd_pub = self.create_publisher(String, '/jeff/command', 10)
        self.say_pub = self.create_publisher(String, '/jeff/say', 10)

    def on_text(self, msg):
        cmd = parse(msg.data)
        if cmd is None:
            self.get_logger().info(f'Not a command: "{msg.data}"')
            self.say_pub.publish(String(data="Sorry, I didn't get that."))
            return
        self.get_logger().info(f'"{msg.data}" -> {cmd}')
        self.cmd_pub.publish(String(data=json.dumps(cmd)))


def main():
    rclpy.init()
    node = ParserNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
