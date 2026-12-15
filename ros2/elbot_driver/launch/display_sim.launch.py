"""Optional visualization for owners of the separately supplied S-5 model."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('elbot_s5_description'))
    description = (share / 'urdf/elbot_s5.urdf').read_text()
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}],
             remappings=[('joint_states', '/elbot_sim/joint_states')]),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', str(share / 'rviz/elbot_s5.rviz')]),
    ])
