"""Exercise the simulated ROS graph started by quickstart.sh. No hardware transport."""
from math import isclose, radians
from pathlib import Path
from time import monotonic

import rclpy
from action_msgs.msg import GoalStatus
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState

from elbot_interfaces.action import Move
from elbot_interfaces.srv import GetOutputs, ReadInput, SetOutput


def check(ok, message):
    if not ok:
        raise RuntimeError(message)


def main():
    check({p.name for p in Path('/sys/class/net').glob('*')} == {'lo'},
          'Use bash ros2/quickstart.sh in the full SDK checkout')
    rclpy.init(args=[])
    node = rclpy.create_node('elbot_quick_check', namespace='/elbot_sim')
    action = ActionClient(node, Move, 'elbot/move')

    def wait(future):
        rclpy.spin_until_future_complete(node, future, timeout_sec=6)
        check(future.done(), 'ROS request timed out')
        return future.result()

    def receive(kind, topic, matches):
        values = []
        sub = node.create_subscription(kind, topic, values.append, 1)
        try:
            deadline = monotonic() + 8
            while monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.15)
                if values and matches(values[-1]):
                    return values[-1]
            raise RuntimeError('No matching sample on /elbot_sim/' + topic)
        finally:
            node.destroy_subscription(sub)

    def call(kind, service, **args):
        client = node.create_client(kind, 'elbot/' + service)
        try:
            check(client.wait_for_service(timeout_sec=5), 'Missing service ' + service)
            reply = wait(client.call_async(kind.Request(**args)))
            check(reply.success, reply.message)
            return reply
        finally:
            node.destroy_client(client)

    def move(**args):
        handle = wait(action.send_goal_async(Move.Goal(**args)))
        check(handle.accepted, 'Goal rejected')
        reply = wait(handle.get_result_async())
        check(reply.status == GoalStatus.STATUS_SUCCEEDED and reply.result.verified,
              'Move failed: ' + reply.result.message)

    names = [f'joint_{i}' for i in range(1, 7)]
    try:
        receive(DiagnosticArray, 'diagnostics', lambda msg: any(
            item.hardware_id == 'ELBOT-SIM' and item.level == item.OK for item in msg.status))
        initial = receive(JointState, 'joint_states', lambda msg: list(msg.name) == names)
        check(action.wait_for_server(timeout_sec=5), 'Missing /elbot_sim/elbot/move')
        print('ELBOT-SIM | 6 joints | simulation only')
        target = list(initial.position)
        target[5] = radians(47)
        move(kind=Move.Goal.JOINTS, target=target, speed=.1, acceleration=.4, jerk=2.)
        receive(JointState, 'joint_states', lambda msg: list(msg.name) == names
                and isclose(msg.position[5], target[5], abs_tol=1e-5))
        print('Simulated J6 = 47.00 deg')
        check(call(ReadInput, 'read_input', index=0, analog=True).value == 2048, 'Unexpected A0')
        for value in (1, 0):
            call(SetOutput, 'set_output', index=3, value=value)
            check(call(GetOutputs, 'get_outputs').values[3] == value, 'D3 readback mismatch')
        print('A0 = 2048 | D3 = 1 -> 0')
        move(kind=Move.Goal.LINEAR, target=[.455, .12, .30], speed=.01, acceleration=.05, jerk=.5)
        receive(PoseStamped, 'elbot/pose', lambda msg: msg.header.frame_id == 'elbot_base'
                and isclose(msg.pose.position.x, .455, abs_tol=1e-6))
        print('X = 0.455 m | verified')
        print('PASS ELBOT ROS 2 basic simulation')
    finally:
        action.destroy()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
