from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='diffdrive_xiaomimi',
            executable='diffdrive_node',
            name='diffdrive_serial'
        ),
        Node(
            package='diffdrive_xiaomimi',
            executable='teleop_node',
            name='teleop_twist_keyboard'
        ),
    ])
