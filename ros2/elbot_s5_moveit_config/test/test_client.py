"""No ROS network or hardware required. Set ELBOT_DESCRIPTION to the model directory."""
from math import cos, sin
from unittest import TestCase, main
import numpy as np
from elbot_moveit import Elbot, PlanningError
from elbot_moveit.kinematics import rotation, quaternion


class ClientTests(TestCase):
    def setUp(self):
        self.arm = Elbot()
        self.addCleanup(self.arm.close)
        self.xyz = self.arm.pose[0]

    def part(self):
        x, y, z = self.xyz
        self.arm.add_box('part', (x,y,z-.022), (.035,.035,.04))

    def test_reject_non_simulation(self):
        for opts in (dict(simulation=False), dict(backend='serial'), dict(backend='ethernet')):
            with self.assertRaises(ValueError):
                Elbot(**opts)

    def test_closed(self):
        self.arm.close()
        with self.assertRaises(PlanningError):
            self.arm.move_joints([0]*6)

    def test_bad_goals(self):
        for v in ([0]*5, [0]*7, [float('nan')]*6, [float('inf')]*6, ['0']*6, [True,0,0,0,0,0]):
            with self.assertRaises(ValueError):
                self.arm.plan_joints(v)
        with self.assertRaises(PlanningError):
            self.arm.plan_joints([20]*6)
        with self.assertRaises(PlanningError):
            self.arm.move_to(10,0,0)
        with self.assertRaises(ValueError):
            self.arm.move_to(*self.xyz, xyzw=[0]*4)
        self.assertEqual(self.arm.joints, (0.,)*6)

    def test_pose(self):
        x,y,z = self.xyz
        goal = (x+.02, y-.035, z+.025)
        orient = (0.,0.,sin(.05),cos(.05))
        self.arm.move_to(*goal,xyzw=orient)
        np.testing.assert_allclose(self.arm.pose[0],goal,atol=2e-5)
        np.testing.assert_allclose(self.arm.pose[1],orient,atol=1e-4)
        for v in ((1,0,0,0),(0,1,0,0),(0,0,1,0)):
            np.testing.assert_allclose(rotation(quaternion(rotation(v))),rotation(v),atol=1e-9)

    def test_pick_place(self):
        x,y,z = self.xyz
        self.part()
        self.arm.pick('part')
        self.assertEqual(self.arm.holding, 'part')
        self.arm.move_to(x,y,z+.045)
        self.assertGreater(self.arm.box_pose('part')[0][2], z+.02)
        goal = (x+.025,y-.06,z-.022)
        self.arm.place(goal)
        self.assertIsNone(self.arm.holding)
        self.arm.move_to(goal[0],goal[1],z+.04)
        np.testing.assert_allclose(self.arm.box_pose('part')[0],goal,atol=3e-5)

    def test_payload(self):
        self.part()
        self.arm.close_gripper('part')
        with self.assertRaisesRegex(PlanningError,'Payload conflicts'):
            self.arm.add_box('shelf', self.arm.box_pose('part')[0], (.01,)*3)
        self.assertEqual(self.arm.holding, 'part')
        self.arm.open_gripper()
        self.assertIsNone(self.arm.holding)

    def test_carried_collision_along_path(self):
        self.part()
        self.arm.close_gripper('part')
        x,y,z = self.xyz
        self.arm.add_box('stop', (x*cos(.2),x*sin(.2),z-.027), (.012,)*3)
        with self.assertRaisesRegex(PlanningError,'Payload conflicts with stop'):
            self.arm.plan_joints([.4,0,0,0,0,0], detour=False)
        self.assertEqual(self.arm.joints, (0.,)*6)
        self.assertEqual(self.arm.holding, 'part')

    def test_invalid_scene(self):
        with self.assertRaises(ValueError):
            self.arm.add_box('part', (0,0,0), (0,0,0))
        with self.assertRaises(PlanningError):
            self.arm.add_box('part', self.xyz, (.1,)*3)
        self.arm.add_box('part',(1.,1.,1.),(.1,)*3)
        with self.assertRaises(ValueError):
            self.part()
        with self.assertRaises(PlanningError):
            self.arm.close_gripper('part')
        with self.assertRaises(PlanningError):
            self.arm.place(self.xyz)

    def test_invalidate(self):
        p = self.arm.plan_joints([0]*6)
        self.part()
        with self.assertRaises(PlanningError):
            self.arm.execute(p)
        self.arm.remove_box('part')
        p = self.arm.move_joints([0]*6)
        self.assertEqual(p.duration, 0.)
        with self.assertRaises(PlanningError):
            self.arm.execute(p)

    def test_detour(self):
        self.arm.add_box('obstacle',(-.62*cos(.45),-.62*sin(.45),.596),(.065,)*3)
        goal = (.9,0,0,0,0,0)
        with self.assertRaisesRegex(PlanningError, 'obstacle'):
            self.arm.plan_joints(goal, detour=False)
        p = self.arm.plan_joints(goal)
        self.assertEqual(self.arm.joints, (0.,)*6)
        self.assertGreater(max(abs(q[1]) for q in p.positions),.1)
        dt = np.diff(p.times)
        self.assertTrue(np.all(dt > 0))
        dq = np.diff(p.positions, axis=0)
        self.assertLess(np.max(abs(dq)), .01)
        speed = dq/dt[:,None]
        self.assertLess(np.max(abs(speed)), .5)
        accel = 2*np.diff(speed, axis=0)/(dt[1:]+dt[:-1])[:,None]
        self.assertLess(np.max(abs(accel)), 1.)
        self.arm.execute(p)
        self.assertEqual(self.arm.joints, goal)


if __name__ == '__main__':
    main()
