"""Isolated demo namespace. No device or network parameters."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='elbot_driver', executable='driver', namespace='elbot_sim',
             output='screen', parameters=[{'transport': 'sim', 'allow_motion': True,
                                           'allow_io': True}])
    ])
