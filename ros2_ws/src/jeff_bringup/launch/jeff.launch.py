"""Start Jeff: bridge, safety, behavior, command parser, detector, robot model.

    ros2 launch jeff_bringup jeff.launch.py
    ros2 launch jeff_bringup jeff.launch.py vision:=false port:=/dev/ttyUSB0

Then, in a second terminal:  ros2 run jeff_behavior text_input
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('jeff_bringup')
    params = os.path.join(share, 'config', 'jeff.yaml')
    with open(os.path.join(share, 'urdf', 'jeff.urdf')) as f:
        robot_description = f.read()

    port = LaunchConfiguration('port')
    vision = LaunchConfiguration('vision')

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('vision', default_value='true'),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        Node(package='jeff_base', executable='arduino_bridge', name='arduino_bridge',
             parameters=[params, {'port': port}], output='screen'),
        Node(package='jeff_base', executable='safety', name='safety',
             parameters=[params], output='screen'),
        Node(package='jeff_behavior', executable='behavior', name='behavior',
             parameters=[params], output='screen'),
        Node(package='jeff_behavior', executable='command_parser', name='command_parser',
             output='screen'),
        Node(package='jeff_vision', executable='detector', name='detector',
             parameters=[params], output='screen', condition=IfCondition(vision)),
    ])
