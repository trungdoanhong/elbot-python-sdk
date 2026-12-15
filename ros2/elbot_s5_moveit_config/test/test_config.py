import os
from pathlib import Path
import sys
import tempfile
import runpy
import unittest
import xml.etree.ElementTree as ET
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import model as m

SOURCE = Path(os.environ.get('ELBOT_DESCRIPTION', '.')) / 'urdf/elbot_s5.urdf'


@unittest.skipUnless(os.environ.get("ELBOT_DESCRIPTION"), "Set ELBOT_DESCRIPTION to the external S-5 package")
class OfflineTests(unittest.TestCase):
    def setUp(self):
        self.params = m.build(SOURCE)
        self.robot = ET.fromstring(self.params['robot_description'])
        self.srdf = ET.fromstring(self.params['robot_description_semantic'])

    def test_mock_only(self):
        self.assertEqual([e.text for e in self.robot.iter('plugin')], ['mock_components/GenericSystem'])
        hw = self.robot.findall('ros2_control')
        self.assertEqual(len(hw), 1)
        self.assertEqual(hw[0].attrib, dict(type='system', name='ElbotS5Mock'))
        self.assertEqual([j.get('name') for j in hw[0].findall('joint')], m.JOINTS)
        for j in hw[0].findall('joint'):
            limit = self.robot.find("joint[@name='%s']/limit" % j.get('name'))
            for tag in ('command_interface', 'state_interface'):
                self.assertEqual([i.get('name') for i in j.findall(tag)], ['position'])
            self.assertEqual(float(j.find('state_interface/param').text), 0)
            for key, bound in [('min', 'lower'), ('max', 'upper')]:
                actual = j.find("command_interface/param[@name='%s']" % key)
                self.assertEqual(float(actual.text), float(limit.get(bound)))

    def test_only_adjacent_exclusions(self):
        self.assertEqual(self.srdf.get('name'), self.robot.get('name'))
        chain = self.srdf.find("group[@name='arm']/chain")
        self.assertEqual(chain.attrib, dict(base_link='base_link', tip_link='tool0'))
        pairs = {(e.get('link1'), e.get('link2')) for e in self.srdf.findall('disable_collisions')}
        self.assertEqual(pairs, set(zip(m.LINKS[:6], m.LINKS[1:7])))

    def test_existing_driver(self):
        driver = Path(__file__).resolve().parents[2] / 'elbot_driver/elbot_driver/core.py'
        if not driver.exists():
            self.skipTest('Optional driver package not present')
        self.assertEqual(runpy.run_path(str(driver))['NAMES'], m.JOINTS)

    def test_planning(self):
        plan = self.params['ompl']
        self.assertIn(plan['arm']['default_planner_config'], plan['planner_configs'])
        self.assertTrue(any(x.endswith('/ValidateSolution') for x in plan['response_adapters']))
        self.assertTrue(any(x.endswith('/CheckStartStateCollision') for x in plan['request_adapters']))
        self.assertEqual(set(self.params['robot_description_planning']['joint_limits']), set(m.JOINTS))
        self.assertEqual(set(self.params['robot_description_kinematics']), {'arm'})

    def test_controller_pair(self):
        handlers = self.params['moveit_simple_controller_manager']
        self.assertEqual(handlers['controller_names'], [m.ARM])
        actual = handlers[m.ARM]
        self.assertEqual(actual['action_ns'], 'follow_joint_trajectory')
        self.assertEqual(actual['type'], 'FollowJointTrajectory')
        controllers = m.read_yaml('ros2_controllers.yaml')
        manager = controllers['controller_manager']['ros__parameters']
        self.assertEqual(manager[m.ARM]['type'], 'joint_trajectory_controller/JointTrajectoryController')
        self.assertEqual(actual['joints'], controllers[m.ARM]['ros__parameters']['joints'])

    def test_isolation(self):
        with patch.dict(os.environ, {}, clear=True):
            with self.assertRaises(RuntimeError):
                m.isolation()
            os.environ.update(ROS_DOMAIN_ID='86', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
            m.isolation()
            os.environ['ROS_STATIC_PEERS'] = 'other'
            with self.assertRaises(RuntimeError):
                m.isolation()

    def test_reject_bad_input(self):
        for change in ('plugin', 'wrong_order', 'range'):
            robot = ET.parse(SOURCE)
            if change == 'plugin':
                ET.SubElement(robot.getroot(), 'ros2_control')
            elif change == 'wrong_order':
                robot.find('joint/child').set('link', 'tool0')
            else:
                robot.find('joint/limit').set('upper', '0.01')
            with tempfile.TemporaryDirectory() as directory:
                target = Path(directory) / 'bad.urdf'
                robot.write(target)
                with self.assertRaises(ValueError):
                    m.build(target)


if __name__ == '__main__':
    unittest.main()
