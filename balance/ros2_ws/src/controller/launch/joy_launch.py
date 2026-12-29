from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='joy',
            executable='joy_node',
        ),
        Node(
            package='car_driver',
            executable='driver',
        ),
        Node(
            package='controller',
            executable='joy_ctrl',
        ),
    ])