"""MoveIt service/action backend restricted to a dedicated loopback-only mock graph."""
import math
import os
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.context import Context
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from action_msgs.msg import GoalStatus
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject, Constraints,
                             JointConstraint, MoveItErrorCodes, PlanningScene,
                             PlanningSceneComponents, RobotState)
from moveit_msgs.srv import ApplyPlanningScene, GetMotionPlan, GetPlanningScene, GetStateValidity
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive

from .client import Plan
from .kinematics import JOINTS, PlanningError, quaternion, rotation, mm
from .trajectory import validate

ARM = 'elbot_sim_arm_controller'


def require(ok, msg):
    if not ok:
        raise PlanningError(msg)


def isolated():
    require(os.environ.get('ROS_DOMAIN_ID') == '86'
            and os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST'
            and not os.environ.get('ROS_STATIC_PEERS') and not os.environ.get('ROS_DISCOVERY_SERVER')
            and {p.name for p in Path('/sys/class/net').glob('*')} == {'lo'},
            'Run in a loopback-only Linux simulation, domain 86, LOCALHOST and no peers')


def state(q):
    return RobotState(is_diff=True, joint_state=JointState(name=list(JOINTS), position=list(q)))


def collision(name, frame, data=None):
    obj = CollisionObject(id=name)
    obj.header.frame_id = frame
    obj.pose.orientation.w = 1.
    if data is None:
        obj.operation = CollisionObject.REMOVE
    else:
        t, size = data
        obj.operation = CollisionObject.ADD
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = map(float, t[:3,3])
        rot = pose.orientation
        rot.x, rot.y, rot.z, rot.w = quaternion(t[:3,:3])
        obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(map(float,size)))]
        obj.primitive_poses = [pose]
    return obj


def near(actual, expected):
    return len(actual) == len(expected) == 6 and all(abs(x-y) < .002 for x,y in zip(actual,expected))


class MoveIt:
    def __init__(self, folder):
        isolated()
        self.description = (folder/'urdf/elbot_s5.urdf').read_text()
        self.context = Context()
        self.context.init(args=[])
        self.node = rclpy.create_node('elbot_sim_client', context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.services = {}
        self.action = ActionClient(self.node, ExecuteTrajectory, '/execute_trajectory')
        self.expected = (set(), set())
        self.trajectory = None
        try:
            self.verify()
        except BaseException:
            self.close()
            raise

    def close(self):
        self.action.destroy()
        self.executor.shutdown()
        self.node.destroy_node()
        self.context.try_shutdown()

    def wait(self, future, timeout=8.):
        self.executor.spin_until_future_complete(future, timeout_sec=timeout)
        require(future.done() and not future.cancelled(), 'Simulation timeout. Restart the mock graph.')
        return future.result()

    def call(self, service, name, request=None, timeout=8.):
        if name not in self.services:
            self.services[name] = self.node.create_client(service, name)
        client = self.services[name]
        require(client.wait_for_service(timeout_sec=5.), 'Service unavailable ' + name)
        return self.wait(client.call_async(request or service.Request()), timeout)

    def check_objects(self):
        req = GetPlanningScene.Request()
        req.components.components = (PlanningSceneComponents.WORLD_OBJECT_NAMES |
                                     PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
        scene = self.call(GetPlanningScene, '/get_planning_scene', req).scene
        ids = ({o.id for o in scene.world.collision_objects},
               {o.object.id for o in scene.robot_state.attached_collision_objects})
        require(ids == self.expected, 'Unexpected scene. Use a fresh, dedicated simulation.')

    def world_box(self, name):
        """Read back the actual released primitive from MoveIt, including object pose."""
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
        world = self.call(GetPlanningScene, '/get_planning_scene', req).scene.world
        matches = [o for o in world.collision_objects if o.id == name]
        require(len(matches) == 1, 'Missing world object ' + name)
        obj = matches[0]
        require(obj.header.frame_id == 'base_link' and len(obj.primitives) == 1
                and obj.primitives[0].type == SolidPrimitive.BOX
                and len(obj.primitive_poses) == 1, 'Unexpected object geometry or frame')

        def matrix(pose):
            m = np.eye(4)
            p, q = pose.position, pose.orientation
            m[:3,3] = p.x, p.y, p.z
            m[:3,:3] = rotation((q.x, q.y, q.z, q.w))
            return m

        return mm(matrix(obj.pose), matrix(obj.primitive_poses[0]))

    def verify(self):
        isolated()
        hw = self.call(ListHardwareComponents, '/controller_manager/list_hardware_components').component
        require(len(hw) == 1 and hw[0].name == 'ElbotS5Mock' and hw[0].state.label == 'active'
                and hw[0].plugin_name == 'mock_components/GenericSystem', 'Unexpected hardware')
        ctrl = self.call(ListControllers, '/controller_manager/list_controllers').controller
        require({c.name for c in ctrl if c.state == 'active'} == {ARM, 'joint_state_broadcaster'},
                'Unexpected controllers')
        require(self.node.count_publishers('/joint_states') == 1, 'Expected one joint state publisher')
        self.check_objects()

    def joints(self, expected=None):
        values = []

        def receive(msg):
            if sorted(msg.name) == list(JOINTS) and len(msg.position) == 6:
                q = tuple(msg.position[msg.name.index(n)] for n in JOINTS)
                if all(map(math.isfinite,q)) and (expected is None or near(q, expected)):
                    values.append(q)

        sub = self.node.create_subscription(JointState, '/joint_states', receive, 1)
        try:
            deadline = time.monotonic()+3.
            while not values and time.monotonic() < deadline:
                self.executor.spin_once(timeout_sec=.1)
            require(values, 'Missing or unexpected mock joint positions')
            return values[-1]
        finally:
            self.node.destroy_subscription(sub)

    def change(self, name, objects, carried, previous):
        self.verify()
        diff = PlanningScene(is_diff=True)
        diff.robot_state.is_diff = True
        # MoveIt consumes the world object when attaching it and returns it to
        # the world on detach. A second REMOVE makes ApplyPlanningScene fail.
        attach = carried and carried[0] == name
        if attach or (previous and previous[0] == name):
            obj = collision(name, 'tool0', carried[1:] if attach else None)
            diff.robot_state.attached_collision_objects = [AttachedCollisionObject(
                link_name='tool0', object=obj, touch_links=['tool0','link_5','link_6'])]
        else:
            diff.world.collision_objects = [collision(name, 'base_link', objects.get(name))]
        require(self.call(ApplyPlanningScene, '/apply_planning_scene',
                          ApplyPlanningScene.Request(scene=diff)).success, 'Scene rejected')
        self.expected = (set(objects), {carried[0]} if carried else set())
        self.check_objects()

    def valid(self, q):
        req = GetStateValidity.Request(robot_state=state(q), group_name='arm')
        require(self.call(GetStateValidity, '/check_state_validity', req).valid, 'Invalid MoveIt state')

    def plan(self, start, goal, revision):
        self.trajectory = None
        self.verify()
        self.joints(start)
        self.valid(start)
        if max(abs(x-y) for x,y in zip(start,goal)) < 1e-10:
            return Plan((start,), (0.,), revision, 'stationary')
        self.valid(goal)
        request = GetMotionPlan.Request()
        motion = request.motion_plan_request
        motion.group_name = 'arm'
        motion.pipeline_id = 'ompl'
        motion.planner_id = 'RRTConnectkConfigDefault'
        motion.allowed_planning_time = 5.
        motion.num_planning_attempts = 2
        motion.max_velocity_scaling_factor = .4
        motion.max_acceleration_scaling_factor = .4
        motion.start_state = state(start)
        motion.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=n, position=q, tolerance_above=.0005,
                            tolerance_below=.0005, weight=1.) for n,q in zip(JOINTS,goal)])]
        result = self.call(GetMotionPlan, '/plan_kinematic_path', request, 20.).motion_plan_response
        require(result.error_code.val == MoveItErrorCodes.SUCCESS, f'Planning error {result.error_code.val}')
        path = result.trajectory.joint_trajectory
        require(not result.trajectory.multi_dof_joint_trajectory.points, 'Unexpected multi-DOF path')
        samples = validate(path, self.description, start, goal)
        times = tuple(p.time_from_start.sec + p.time_from_start.nanosec*1e-9 for p in path.points)
        self.trajectory = result.trajectory
        return Plan(tuple(map(tuple,samples)), times, revision, 'ompl')

    def execute(self, plan, check):
        self.verify()
        self.joints(plan.positions[0])
        self.valid(plan.positions[0])
        if plan.planner == 'stationary':
            return self.joints(plan.positions[0])
        require(self.trajectory is not None, 'Missing MoveIt trajectory')
        for a,b in zip(plan.positions, plan.positions[1:]):
            count = max(1, math.ceil(max(abs(x-y) for x,y in zip(a,b))/.009))
            for i in range(1,count+1):
                sample = [x+(y-x)*i/count for x,y in zip(a,b)]
                check(sample)
                self.valid(sample)
        require(self.action.wait_for_server(timeout_sec=5.), 'No execution action')
        self.verify()
        self.joints(plan.positions[0])
        goal = ExecuteTrajectory.Goal(trajectory=self.trajectory, controller_names=[ARM])
        self.trajectory = None
        handle = self.wait(self.action.send_goal_async(goal))
        require(handle.accepted, 'Mock action rejected')
        try:
            result = self.wait(handle.get_result_async(), 2*plan.duration+10)
        except BaseException:
            self.wait(handle.cancel_goal_async(), 2.)
            raise
        require(result.status == GoalStatus.STATUS_SUCCEEDED and
                result.result.error_code.val == MoveItErrorCodes.SUCCESS, 'Mock execution failed')
        return self.joints(plan.positions[-1])
