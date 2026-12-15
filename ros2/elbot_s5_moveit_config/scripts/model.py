"""Build a mock-only description in memory. No import from the controller SDK."""
import math
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config'
JOINTS = [f'joint_{i}' for i in range(1, 7)]
LINKS = ['base_link'] + [f'link_{i}' for i in range(1, 7)] + ['tool0']
ARM = 'elbot_sim_arm_controller'
MOCK = 'mock_components/GenericSystem'
# Simulation assumptions only. No measured hardware limits.
VELOCITY = 0.5
ACCELERATION = 1.0


def isolation():
    if (os.environ.get('ROS_DOMAIN_ID') != '86'
            or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'
            or os.environ.get('ROS_STATIC_PEERS') or os.environ.get('ROS_DISCOVERY_SERVER')):
        raise RuntimeError('Use a clean isolated simulation domain (86, LOCALHOST, no peers)')


def require(ok, message):
    if not ok:
        raise ValueError(message)


def read_yaml(name):
    return yaml.safe_load((CONFIG / name).read_text())


def poses(semantic):
    out = {}
    for state in semantic.findall('group_state'):
        vals = state.findall('joint')
        require(state.get('group') == 'arm' and [j.get('name') for j in vals] == JOINTS,
                'Bad pose joint order')
        out[state.attrib['name']] = [float(j.attrib['value']) for j in vals]
    require(set(out) == {'cad_zero', 'demo'} and out['cad_zero'] == [0.] * 6, 'Invalid poses')
    return out


def build(source):
    root = ET.parse(source).getroot()
    require(root.tag == 'robot' and root.get('name') == 'elbot_s5', 'Unexpected model')
    require(not any(e.tag in ('ros2_control', 'gazebo', 'transmission', 'plugin')
                    for e in root.iter()), 'Only a passive CAD description is accepted')
    semantic = (CONFIG / 'elbot_s5.srdf').read_text()
    states = poses(ET.fromstring(semantic))
    require(len(root.findall('joint')) == 7, 'Unexpected joint count')
    fixed = root.find("joint[@name='tool0_fixed']")
    require(fixed is not None and fixed.get('type') == 'fixed'
            and fixed.find('parent').get('link') == 'link_6'
            and fixed.find('child').get('link') == 'tool0', 'Missing fixed tool frame')
    system = ET.SubElement(root, 'ros2_control', name='ElbotS5Mock', type='system')
    ET.SubElement(ET.SubElement(system, 'hardware'), 'plugin').text = MOCK
    limits = {}
    for i, name in enumerate(JOINTS):
        j = root.find(f"joint[@name='{name}']")
        require(j is not None and j.get('type') == 'revolute'
                and j.find('parent').get('link') == LINKS[i]
                and j.find('child').get('link') == LINKS[i+1], f'Unexpected topology: {name}')
        limit = j.find('limit').attrib
        low, high = float(limit['lower']), float(limit['upper'])
        require(math.isfinite(low) and math.isfinite(high) and low < high and
                all(low <= pose[i] <= high for pose in states.values()), 'Invalid range: ' + name)
        require(float(limit['velocity']) >= VELOCITY, 'Check nominal velocity')
        joint = ET.SubElement(system, 'joint', name=name)
        command = ET.SubElement(joint, 'command_interface', name='position')
        for key, value in [('min', low), ('max', high)]:
            ET.SubElement(command, 'param', name=key).text = str(value)
        state = ET.SubElement(joint, 'state_interface', name='position')
        ET.SubElement(state, 'param', name='initial_value').text = str(states['cad_zero'][i])
        limits[name] = dict(has_velocity_limits=True, max_velocity=VELOCITY,
                            has_acceleration_limits=True, max_acceleration=ACCELERATION)
    controller = read_yaml('ros2_controllers.yaml')[ARM]['ros__parameters']
    require(controller['joints'] == JOINTS and
            controller['command_interfaces'] == controller['state_interfaces'] == ['position']
            and not controller['allow_partial_joints_goal'], 'Unexpected controller contract')
    return {
        'robot_description': ET.tostring(root, encoding='unicode'),
        'robot_description_semantic': semantic,
        'robot_description_kinematics': read_yaml('kinematics.yaml'),
        'robot_description_planning': {'joint_limits': limits},
        'planning_pipelines': ['ompl'],
        'default_planning_pipeline': 'ompl',
        'ompl': read_yaml('ompl_planning.yaml'),
        'moveit_controller_manager': 'moveit_simple_controller_manager/MoveItSimpleControllerManager',
        'moveit_simple_controller_manager': {
            'controller_names': [ARM],
            ARM: {'type': 'FollowJointTrajectory', 'action_ns': 'follow_joint_trajectory',
                  'default': True, 'joints': JOINTS}},
        'moveit_manage_controllers': False,
        'trajectory_execution': {'allowed_execution_duration_scaling': 1.5,
                                 'allowed_goal_duration_margin': 1.0,
                                 'allowed_start_tolerance': 0.01},
        'publish_robot_description_semantic': True,
        'publish_planning_scene': True,
        'publish_geometry_updates': True,
        'publish_state_updates': True,
        'publish_transforms_updates': True,
    }
