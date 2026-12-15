"""Hardware-free simulation. Requires the separately provided description."""
from pathlib import Path
import runpy
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

model = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'scripts/model.py'))


def after_success(process, actions):
    def finish(event, context):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason='Mock controller failed to activate'))]
        return actions
    return RegisterEventHandler(OnProcessExit(target_action=process, on_exit=finish))


def graph(source, plugin_env=None):
    config = model['build'](source)
    config['robot_description'] = ParameterValue(config['robot_description'], value_type=str)
    config['robot_description_semantic'] = ParameterValue(
        config['robot_description_semantic'], value_type=str)
    params = str(model['CONFIG'] / 'ros2_controllers.yaml')
    state = Node(package='robot_state_publisher', executable='robot_state_publisher',
                 parameters=[{'robot_description': config['robot_description']}],
                 output='screen', on_exit=EmitEvent(event=Shutdown()))
    manager = Node(package='controller_manager', executable='ros2_control_node',
                   parameters=[params], remappings=[('robot_description', '/robot_description')],
                   output='screen', on_exit=EmitEvent(event=Shutdown()))

    def spawner(name, extra):
        return Node(package='controller_manager', executable='spawner', output='screen',
                    arguments=[name, '-c', '/controller_manager',
                               '--controller-manager-timeout', '30'] + extra)

    broadcaster = spawner('joint_state_broadcaster', [])
    arm = spawner(model['ARM'], ['--param-file', params])
    move_group = Node(additional_env=plugin_env or {},
                      package='moveit_ros_move_group', executable='move_group',
                      parameters=[config, {'allow_trajectory_execution': True}],
                      output='screen', on_exit=EmitEvent(event=Shutdown()))
    viewer = Node(package='rviz2', executable='rviz2', output='screen',
                  parameters=[config], condition=IfCondition(LaunchConfiguration('rviz')),
                  arguments=['-d', str(model['CONFIG'] / 'simulation.rviz')])
    return [after_success(broadcaster, [arm]), after_success(arm, [move_group, viewer]),
            state, manager, broadcaster]


def start(context):
    model['isolation']()
    required = ['elbot_s5_description', 'robot_state_publisher', 'controller_manager',
                'hardware_interface', 'joint_state_broadcaster', 'joint_trajectory_controller',
                'moveit_ros_move_group', 'moveit_kinematics', 'moveit_planners_ompl',
                'moveit_simple_controller_manager']
    if IfCondition(LaunchConfiguration('rviz')).evaluate(context):
        required.extend(['rviz2', 'moveit_ros_visualization'])
    for package in required:
        get_package_share_directory(package)
    share = Path(get_package_share_directory('elbot_s5_description'))
    # On Jazzy, callback groups can outlive pluginlib's reference to the controller
    # manager. Keep its shared object loaded until move_group exits (Linux only).
    prefix = Path(get_package_prefix('moveit_simple_controller_manager'))
    library = prefix / 'lib/libmoveit_simple_controller_manager.so'
    plugin_env = {'LD_PRELOAD': str(library)} if library.is_file() else {}
    return graph(share / 'urdf/elbot_s5.urdf', plugin_env)


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('rviz', default_value='false',
                                                     choices=['true', 'false']),
                              OpaqueFunction(function=start)])
