"""Read J1..J6 and move simulated J6 to 47 degrees. Zero stamp blocks hardware."""
from math import degrees, radians

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState

from elbot_interfaces.action import Move

from .core import NAMES


def wait(node, future):
    rclpy.spin_until_future_complete(node, future, timeout_sec=8)
    if not future.done():
        raise RuntimeError('Demo timeout. Check sim.launch.py and the ROS domain.')
    return future.result()


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node('elbot_demo')
    client = ActionClient(node, Move, '/elbot_sim/elbot/move')
    try:
        received = rclpy.task.Future()
        def receive(msg):
            if not received.done() and list(msg.name) == NAMES:
                received.set_result(msg.position)

        node.create_subscription(JointState, '/elbot_sim/joint_states', receive, 1)
        target = list(wait(node, received))
        if not client.wait_for_server(timeout_sec=5):
            raise RuntimeError('Start the simulation first')
        target[5] = radians(47)
        goal = Move.Goal(kind=Move.Goal.JOINTS, target=target, speed=0.1,
                         acceleration=0.4, jerk=2.0)
        handle = wait(node, client.send_goal_async(goal))
        if not handle.accepted:
            raise RuntimeError('Goal rejected')
        reply = wait(node, handle.get_result_async())
        if reply.status != GoalStatus.STATUS_SUCCEEDED or not reply.result.verified:
            raise RuntimeError(reply.result.message)
        print(f'Simulated J6 = {degrees(reply.result.endpoint[5]):.2f} deg')
    finally:
        client.destroy()
        node.destroy_node()
        rclpy.try_shutdown()
