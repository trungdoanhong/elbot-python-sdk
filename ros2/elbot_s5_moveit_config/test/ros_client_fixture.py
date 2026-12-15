"""Local ROS graph exercising the installed API. No MoveIt, controller or physical devices."""
import threading
import rclpy
from rclpy.action import ActionServer
from rclpy.executors import SingleThreadedExecutor
from builtin_interfaces.msg import Duration
from controller_manager_msgs.msg import ControllerState, HardwareComponentState
from trajectory_msgs.msg import JointTrajectoryPoint
from elbot_moveit import Elbot, PlanningError
from elbot_moveit.ros import (ARM, JOINTS, ApplyPlanningScene, CollisionObject,
                             ExecuteTrajectory, GetMotionPlan, GetPlanningScene,
                             GetStateValidity, JointState, ListControllers,
                             ListHardwareComponents, MoveItErrorCodes, isolated)


class Fixture:
    """Emulate response contracts only. Two endpoints, no collision or motion engine."""

    def __init__(self, node):
        self.q = [0.]*6
        self.plugin = 'mock_components/GenericSystem'
        self.block = False
        self.world = {}
        self.held = {}
        self.events = []
        self.moves = 0
        self.checks = 0
        assert not node.count_publishers('/joint_states')
        pub = node.create_publisher(JointState, '/joint_states', 1)
        node.create_timer(.02, lambda: pub.publish(JointState(name=list(JOINTS), position=self.q)))
        for service, name, handler in [
            (ListHardwareComponents, '/controller_manager/list_hardware_components', self.hardware),
            (ListControllers, '/controller_manager/list_controllers', self.controllers),
            (GetPlanningScene, '/get_planning_scene', self.get),
            (ApplyPlanningScene, '/apply_planning_scene', self.apply),
            (GetMotionPlan, '/plan_kinematic_path', self.plan),
            (GetStateValidity, '/check_state_validity', self.valid)]:
            node.create_service(service, name, handler)
        self.action = ActionServer(node, ExecuteTrajectory, '/execute_trajectory', self.echo)

    def hardware(self, req, res):
        component = HardwareComponentState(name='ElbotS5Mock', plugin_name=self.plugin)
        component.state.label = 'active'
        res.component = [component]
        return res

    def controllers(self, req, res):
        res.controller = [ControllerState(name=n, state='active')
                          for n in [ARM,'joint_state_broadcaster']]
        return res

    def get(self, req, res):
        res.scene.world.collision_objects = list(self.world.values())
        res.scene.robot_state.attached_collision_objects = list(self.held.values())
        return res

    def apply(self, req, res):
        scene = req.scene
        assert scene.is_diff and scene.robot_state.is_diff
        for target, entries, frame in [
                (self.world, scene.world.collision_objects, 'base_link'),
                (self.held, scene.robot_state.attached_collision_objects, 'tool0')]:
            for item in entries:
                obj = item if frame == 'base_link' else item.object
                assert obj.header.frame_id == frame
                if obj.operation == CollisionObject.ADD:
                    assert len(obj.primitives[0].dimensions) == 3
                    if target is self.held:
                        self.world.pop(obj.id)
                    target[obj.id] = item
                else:
                    if target is self.held:
                        self.world[obj.id] = target[obj.id].object
                    del target[obj.id]
        self.events.append((tuple(self.world),tuple(self.held)))
        res.success = True
        return res

    def valid(self, req, res):
        assert req.group_name == 'arm' and req.robot_state.is_diff
        self.checks += 1
        res.valid = not self.block
        return res

    def plan(self, req, res):
        m = req.motion_plan_request
        assert m.group_name == 'arm' and m.pipeline_id == 'ompl' and m.start_state.is_diff
        assert list(m.start_state.joint_state.position) == self.q
        constraints = m.goal_constraints[0].joint_constraints
        assert [c.joint_name for c in constraints] == list(JOINTS)
        reply = res.motion_plan_response
        reply.error_code.val = MoveItErrorCodes.SUCCESS
        path = reply.trajectory.joint_trajectory
        path.joint_names = list(JOINTS)
        path.points = [JointTrajectoryPoint(positions=self.q), JointTrajectoryPoint(
            positions=[c.position for c in constraints], time_from_start=Duration(sec=4))]
        return res

    def echo(self, handle):
        assert list(handle.request.controller_names) == [ARM]
        self.q = list(handle.request.trajectory.joint_trajectory.points[-1].positions)
        self.moves += 1
        handle.succeed()
        result = ExecuteTrajectory.Result()
        result.error_code.val = MoveItErrorCodes.SUCCESS
        return result


def main():
    isolated()
    rclpy.init(args=[])
    node = rclpy.create_node('elbot_interface_fixture')
    fixture = Fixture(node)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin)
    thread.start()
    try:
        with Elbot(backend='moveit') as arm:
            (x,y,z), _ = arm.pose
            arm.add_box('part',(x,y,z-.022),(.035,.035,.04))
            arm.pick('part')
            arm.move_to(x,y,z+.045)
            arm.move_to(x+.025,y-.06,z+.045)
            arm.place((x+.025,y-.06,z-.022))
            arm.move_to(x+.025,y-.06,z+.045)
            arm.remove_box('part')
            assert fixture.events == [(('part',),()),((),('part',)),(('part',),()),((),())]
            assert fixture.moves == 5 and fixture.checks > 10
            print('ROS services + action fixture | moves',fixture.moves,'| checks',fixture.checks,
                  '| scene',fixture.events)
            p = arm.plan_joints([0.]*6)
            fixture.block = True
            try:
                arm.execute(p)
            except PlanningError as exc:
                assert 'Invalid MoveIt state' in str(exc)
            else:
                raise AssertionError('Expected invalid state rejection')
            assert fixture.moves == 5
            print('Changed validity rejected before dispatch')
        fixture.plugin = 'unexpected_fixture'
        try:
            with Elbot(backend='moveit'):
                raise AssertionError('Unexpected hardware accepted')
        except PlanningError as exc:
            assert 'Unexpected hardware' in str(exc)
            print('Unexpected plugin rejected')
    finally:
        executor.shutdown()
        thread.join(3.)
        fixture.action.destroy()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
