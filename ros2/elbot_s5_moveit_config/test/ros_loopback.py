"""Isolated interface test. Uses a test action server, NOT MoveIt or ros2_control."""
import json
from pathlib import Path
import sys
import threading
import time
import uuid

import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory as Follow
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import CollisionObject, PlanningScene, RobotTrajectory
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.action import ActionClient, ActionServer
from rclpy.executors import SingleThreadedExecutor
from rclpy.serialization import deserialize_message, serialize_message
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from model import JOINTS, ARM, build, isolation
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from elbot_moveit.trajectory import validate
from scenario import GOAL, CENTER, RADIUS, OBJECT


def roundtrip(msg):
    return deserialize_message(serialize_message(msg), type(msg))


def main():
    isolation()
    share = Path(get_package_share_directory('elbot_s5_description'))
    cfg = build(share / 'urdf/elbot_s5.urdf')
    description = cfg['robot_description']
    reference = json.loads(Path(sys.argv[1]).read_text())
    scene = PlanningScene(is_diff=True)
    obj = CollisionObject(id=OBJECT, operation=CollisionObject.ADD)
    obj.header.frame_id = 'base_link'
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = CENTER
    obj.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[RADIUS])]
    obj.primitive_poses = [pose]
    scene.world.collision_objects = [obj]
    req = roundtrip(ApplyPlanningScene.Request(scene=scene))
    assert req.scene.world.collision_objects[0] == obj
    trajectory = JointTrajectory(joint_names=JOINTS)
    for i, target in enumerate(reference):
        dt = Duration(sec=i//20, nanosec=i%20*50_000_000)
        trajectory.points.append(JointTrajectoryPoint(positions=target, time_from_start=dt))
    wire = roundtrip(ExecuteTrajectory.Goal(
        trajectory=RobotTrajectory(joint_trajectory=trajectory), controller_names=[ARM]))
    assert wire.controller_names == [ARM] and wire.trajectory.joint_trajectory == trajectory
    print('Serialized ApplyPlanningScene and ExecuteTrajectory requests match original data')

    rclpy.init(args=[])
    ns = '/loopback_' + uuid.uuid4().hex
    server_node = rclpy.create_node('fixture', namespace=ns)
    client_node = rclpy.create_node('probe', namespace=ns)
    action_name = 'test_only/follow_joint_trajectory'
    observed = []

    def replay(handle):
        path = handle.request.trajectory
        try:
            samples = validate(path, description, [0.]*6, GOAL)
        except ValueError as exc:
            handle.abort()
            return Follow.Result(error_code=Follow.Result.INVALID_GOAL, error_string=str(exc))
        if samples != reference:
            handle.abort()
            return Follow.Result(error_code=Follow.Result.INVALID_GOAL)
        # A clocked position echo, no dynamics or external command topics.
        epoch = time.monotonic()
        for i, point in enumerate(path.points):
            dt = point.time_from_start
            time.sleep(max(0., epoch + dt.sec + dt.nanosec*1e-9 - time.monotonic()))
            handle.publish_feedback(Follow.Feedback(
                joint_names=JOINTS, desired=point, actual=point))
        handle.succeed()
        return Follow.Result(error_code=Follow.Result.SUCCESSFUL)

    server = ActionServer(server_node, Follow, action_name, replay)
    executor = SingleThreadedExecutor()
    executor.add_node(server_node)
    thread = threading.Thread(target=executor.spin)
    thread.start()
    client = ActionClient(client_node, Follow, action_name)

    def wait(future):
        rclpy.spin_until_future_complete(client_node, future, timeout_sec=20.)
        if not future.done():
            raise TimeoutError('Loopback timeout')
        return future.result()

    def send(path):
        handle = wait(client.send_goal_async(Follow.Goal(trajectory=path),
                      feedback_callback=lambda msg: observed.append(list(msg.feedback.actual.positions))))
        assert handle.accepted
        return wait(handle.get_result_async())

    try:
        assert client.wait_for_server(timeout_sec=5)
        broken = roundtrip(trajectory)
        broken.points[10].time_from_start = broken.points[9].time_from_start
        bad = send(broken)
        assert bad.status == GoalStatus.STATUS_ABORTED and bad.result.error_code == Follow.Result.INVALID_GOAL
        assert not observed
        print('Fixture rejected duplicate time before replay')
        result = send(wire.trajectory.joint_trajectory)
        assert result.status == GoalStatus.STATUS_SUCCEEDED and result.result.error_code == 0
        deadline = time.monotonic() + 1.
        while len(observed) < len(reference) and time.monotonic() < deadline:
            rclpy.spin_once(client_node, timeout_sec=.05)
        assert observed == reference, len(observed)
        print(f'ROS action loopback only: {len(observed)} matching echoes, last pose {observed[-1]}')
    finally:
        executor.shutdown()
        thread.join(3)
        client.destroy()
        server.destroy()
        server_node.destroy_node()
        client_node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
