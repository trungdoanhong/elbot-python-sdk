"""MoveIt integration check. Requires a fresh dedicated mock launch in an isolated ROS domain."""
import argparse
import math
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import model
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from elbot_moveit.trajectory import validate
from scenario import CENTER, GOAL, MID, OBJECT, RADIUS, interpolate


def check(ok, message):
    if not ok:
        raise RuntimeError(message)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--execute-mock', action='store_true',
                        help='Execute only after verifying the isolated GenericSystem')
    parser.add_argument('--obstacle', action='store_true',
                        help='Block mid-sweep with a test sphere, require a verified detour')
    args = parser.parse_args()
    model.isolation()
    from elbot_moveit.ros import isolated
    isolated()
    from ament_index_python.packages import get_package_share_directory
    from action_msgs.msg import GoalStatus
    from control_msgs.action import FollowJointTrajectory
    from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
    from moveit_msgs.action import ExecuteTrajectory
    from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes, RobotState
    from moveit_msgs.msg import CollisionObject, PlanningScene, PlanningSceneComponents
    from moveit_msgs.srv import ApplyPlanningScene, GetMotionPlan, GetPlanningScene, GetStateValidity
    from geometry_msgs.msg import Pose
    from shape_msgs.msg import SolidPrimitive
    import rclpy
    from rclpy.action import ActionClient
    from sensor_msgs.msg import JointState

    share = Path(get_package_share_directory('elbot_s5_description'))
    cfg = model.build(share / 'urdf/elbot_s5.urdf')
    states = model.poses(ET.fromstring(cfg['robot_description_semantic']))
    start, goal = states['cad_zero'], states['demo']
    if args.obstacle:
        goal = GOAL
    rclpy.init(args=[])
    node = rclpy.create_node('elbot_mock_probe')
    cache = {}
    added = False

    def wait(future, seconds=10):
        rclpy.spin_until_future_complete(node, future, timeout_sec=seconds)
        check(future.done(), 'Timeout. Stop the simulation and inspect it before restarting.')
        return future.result()

    def call(kind, name, req, seconds=10):
        if name not in cache:
            cache[name] = node.create_client(kind, name)
        proxy = cache[name]
        check(proxy.wait_for_service(timeout_sec=8), 'Missing service ' + name)
        return wait(proxy.call_async(req), seconds)

    def check_mock():
        components = call(ListHardwareComponents, '/controller_manager/list_hardware_components',
                          ListHardwareComponents.Request()).component
        check(len(components) == 1 and components[0].name == 'ElbotS5Mock'
              and components[0].plugin_name == model.MOCK and components[0].state.label == 'active',
              'Expected only the active ELBOT mock')
        status = call(ListControllers, '/controller_manager/list_controllers',
                      ListControllers.Request()).controller
        check({c.name for c in status if c.state == 'active'} ==
              {model.ARM, 'joint_state_broadcaster'}, 'Unexpected active controllers')
        check(node.count_publishers('/joint_states') == 1, 'Check joint state publisher ownership')

    def joints(q):
        return RobotState(joint_state=JointState(name=model.JOINTS, position=q))

    def sphere(add):
        obj = CollisionObject(id=OBJECT, operation=CollisionObject.ADD if add else CollisionObject.REMOVE)
        obj.header.frame_id = 'base_link'
        obj.pose.orientation.w = 1.
        if add:
            pose = Pose()
            pose.orientation.w = 1.
            pose.position.x, pose.position.y, pose.position.z = CENTER
            obj.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[RADIUS])]
            obj.primitive_poses = [pose]
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.world.collision_objects = [obj]
        check(call(ApplyPlanningScene, '/apply_planning_scene',
                   ApplyPlanningScene.Request(scene=scene)).success, 'Scene update failed')

    def objects():
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.WORLD_OBJECT_NAMES
        scene = call(GetPlanningScene, '/get_planning_scene', req).scene
        return {obj.id for obj in scene.world.collision_objects}

    def check_sample(q, blocked=False):
        valid = call(GetStateValidity, '/check_state_validity',
                     GetStateValidity.Request(robot_state=joints(q), group_name='arm'))
        if blocked:
            contacts = [(c.contact_body_1, c.contact_body_2) for c in valid.contacts]
            check(not valid.valid and any(OBJECT in pair for pair in contacts),
                  f'Expected contact with {OBJECT}, got {contacts}')
            print('Direct path blocked:', contacts[:3], flush=True)
        else:
            check(valid.valid, f'State invalid or in collision: {q}')

    def check_measured(expected):
        measurements = []
        def receive(msg):
            if sorted(msg.name) == model.JOINTS and len(msg.position) == 6:
                measurements.append([msg.position[msg.name.index(j)] for j in model.JOINTS])
        sub = node.create_subscription(JointState, '/joint_states', receive, 1)
        try:
            deadline = time.monotonic()+4
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.1)
                if measurements and all(abs(x-y) < .002 for x,y in zip(measurements[-1], expected)):
                    return measurements[-1]
            raise RuntimeError('Mock joint state did not reach the expected position')
        finally:
            node.destroy_subscription(sub)

    try:
        ctrl = ActionClient(node, FollowJointTrajectory, '/' + model.ARM + '/follow_joint_trajectory')
        check(ctrl.wait_for_server(timeout_sec=15), 'Missing simulated arm action')
        check_mock()
        check_measured(start)
        check(not objects(), 'Use a fresh simulation with no existing world objects')
        if args.obstacle:
            check_sample(MID)
            sphere(True)
            added = True
            check(objects() == {OBJECT}, 'Scene did not apply sphere')
            check_sample(MID, blocked=True)
        check_sample(start)
        check_sample(goal)
        req = GetMotionPlan.Request()
        plan = req.motion_plan_request
        plan.group_name = 'arm'
        plan.pipeline_id = 'ompl'
        plan.planner_id = 'RRTConnectkConfigDefault'
        plan.allowed_planning_time = 5.
        plan.num_planning_attempts = 2
        plan.max_velocity_scaling_factor = .4
        plan.max_acceleration_scaling_factor = .4
        plan.start_state = joints(start)
        plan.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=j, position=x, tolerance_above=.0005,
                            tolerance_below=.0005, weight=1.) for j,x in zip(model.JOINTS, goal)])]
        result = call(GetMotionPlan, '/plan_kinematic_path', req, 20).motion_plan_response
        check(result.error_code.val == MoveItErrorCodes.SUCCESS, f'OMPL error {result.error_code.val}')
        samples = validate(result.trajectory.joint_trajectory, cfg['robot_description'], start, goal)
        count = 1
        check_sample(samples[0])
        for a, b in zip(samples, samples[1:]):
            steps = max(1, math.ceil(max(abs(x-y) for x, y in zip(a, b)) / .01))
            for i in range(1, steps+1):
                check_sample(interpolate(a, b, i/steps))
            count += steps
        print(f'OMPL: {len(samples)} waypoints, {count} collision checks, '
              f'{result.planning_time:.4f} s planning time', flush=True)
        if args.obstacle:
            deviation = max(abs(v) for sample in samples for v in sample[1:])
            check(deviation > .001, 'No detour in joint space')
            print(f'Max detour outside J1: {deviation:.5f} rad', flush=True)
        if args.execute_mock:
            action = ActionClient(node, ExecuteTrajectory, '/execute_trajectory')
            check(action.wait_for_server(timeout_sec=5), 'No trajectory execution capability')
            check_measured(start)
            check_mock()
            check(objects() == ({OBJECT} if args.obstacle else set()), 'Scene changed')
            observed = []
            sub = node.create_subscription(JointState, '/joint_states',
                    lambda msg: observed.append([msg.position[msg.name.index(j)] for j in model.JOINTS])
                    if sorted(msg.name) == model.JOINTS and len(msg.position) == 6 else None, 10)
            command = ExecuteTrajectory.Goal(trajectory=result.trajectory, controller_names=[model.ARM])
            handle = wait(action.send_goal_async(command))
            check(handle.accepted, 'Trajectory rejected')
            duration = result.trajectory.joint_trajectory.points[-1].time_from_start
            reply = wait(handle.get_result_async(), 2*duration.sec + 20)
            check(reply.status == GoalStatus.STATUS_SUCCEEDED
                  and reply.result.error_code.val == MoveItErrorCodes.SUCCESS, 'Execution failed')
            measured = check_measured(goal)
            node.destroy_subscription(sub)
            check(any(.1*goal[0] < q[0] < .9*goal[0] for q in observed),
                  'No intermediate mock state observed')
            # Recheck the states reported by the controller, including its spline interpolation.
            # This is distinct from checking the planner's discrete trajectory.
            for q in observed:
                check_sample(q)
            error = max(abs(x-y) for x,y in zip(measured,goal))
            print(f'Verified all six mock positions, max error {error:.7f} rad, '
                  f'{len(observed)} collision-free feedback samples', flush=True)
    finally:
        try:
            if added:
                sphere(False)
                check(OBJECT not in objects(), 'Test sphere still present')
                check_sample(MID)
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
