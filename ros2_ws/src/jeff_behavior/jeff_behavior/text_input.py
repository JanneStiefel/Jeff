"""Keyboard stand-in for the microphone. Run in its own terminal:

    ros2 run jeff_behavior text_input

Type commands like "go to the chair", "turn left 45 degrees", "explore", "stop".
An empty line sends "stop". Prints what Jeff says and what it is doing.
"""
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class TextInput(Node):
    def __init__(self):
        super().__init__('text_input')
        self.pub = self.create_publisher(String, '/jeff/text', 10)
        self.create_subscription(String, '/jeff/say', lambda m: print(f'\n  Jeff: {m.data}\n> ', end='', flush=True), 10)
        self.create_subscription(String, '/jeff/status', lambda m: print(f'\n  [{m.data}]\n> ', end='', flush=True), 10)


def main():
    rclpy.init()
    node = TextInput()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    print('Type a command (empty line = stop, Ctrl+D to quit).')
    try:
        while rclpy.ok():
            line = input('> ').strip()
            node.pub.publish(String(data=line or 'stop'))
    except (EOFError, KeyboardInterrupt):
        node.pub.publish(String(data='stop'))
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
