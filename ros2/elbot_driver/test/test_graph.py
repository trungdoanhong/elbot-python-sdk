"""ROS graph tests. Only the SDK simulator and a localhost TCP peer are used."""
from contextlib import contextmanager
import math
import socket
import threading
import time
import uuid

import pytest
import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Time
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from elbot._sim import Simulator
from elbot_driver.node import Driver
from elbot_interfaces.action import Move
from elbot_interfaces.srv import GetOutputs, ReadInput, SetOutput


def wait(client, future):
    rclpy.spin_until_future_complete(client, future, timeout_sec=6)
    assert future.done()
    return future.result()


def call(client, name, service, **fields):
    proxy = client.create_client(service, 'elbot/' + name)
    assert proxy.wait_for_service(timeout_sec=4)
    return wait(client, proxy.call_async(service.Request(**fields)))


def now():
    sec, nano = divmod(time.time_ns(), 10**9)
    return Time(sec=sec, nanosec=nano)


def goal(stamp=None):
    return Move.Goal(kind=Move.Goal.LINEAR, target=[.455, .12, .3],
                     speed=.01, acceleration=.05, jerk=.5, stamp=stamp or Time())


@contextmanager
def graph(*params):
    args = ['--ros-args', '-r', '__ns:=/test_' + uuid.uuid4().hex]
    for param in params:
        args.extend(['-p', param])
    rclpy.init(args=args)
    driver = Driver()
    client = rclpy.create_node('test_client')
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(driver)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    action = ActionClient(client, Move, 'elbot/move')
    try:
        assert action.wait_for_server(timeout_sec=5)
        yield driver, client, action
    finally:
        driver.stopping.set()
        executor.shutdown()
        thread.join(3)
        action.destroy()
        client.destroy_node()
        driver.robot.disconnect()
        driver.server.destroy()
        driver.destroy_node()
        rclpy.try_shutdown()


def test_defaults():
    with graph() as (_, c, a):
        assert not wait(c, a.send_goal_async(goal())).accepted
        assert not call(c, 'set_output', SetOutput, index=2, value=1).success
        assert call(c, 'read_input', ReadInput, analog=True).value == 2048


def test_sim():
    with graph('allow_motion:=true', 'allow_io:=true') as (_, c, a):
        handle = wait(c, a.send_goal_async(goal()))
        assert handle.accepted
        reply = wait(c, handle.get_result_async())
        assert reply.status == GoalStatus.STATUS_SUCCEEDED
        assert reply.result.verified and math.isclose(reply.result.endpoint[0], .455)
        assert call(c, 'set_output', SetOutput, mode=2, index=1, value=34567).success
        reg = call(c, 'get_outputs', GetOutputs)
        assert reg.success and reg.modes[1] == 'Analog16' and reg.values[1] == 34567


@pytest.mark.parametrize('disconnect', [True, False])
def test_hardware_boundary(disconnect):
    received = threading.Event()
    trace = []
    with socket.socket() as listener:
        listener.bind(('127.0.0.1', 0))
        listener.listen()
        listener.settimeout(8)

        def peer():
            mock = Simulator()
            with listener.accept()[0] as conn, conn.makefile('rb') as stream:
                conn.settimeout(10)
                for frame in stream:
                    cmd = frame.decode().strip()
                    trace.append(cmd)
                    if cmd.startswith('G1 '):
                        received.set()
                        if disconnect:
                            return
                        continue
                    conn.sendall((mock.respond(cmd) + '\r\n').encode())

        thread = threading.Thread(target=peer, daemon=True)
        thread.start()
        with graph('transport:=ethernet', 'host:=127.0.0.1',
                   f'port:={listener.getsockname()[1]}', 'expected_model:=ELBOT-SIM',
                   'allow_motion:=true', 'allow_io:=true') as (driver, c, a):
            assert not wait(c, a.send_goal_async(goal())).accepted
            assert not call(c, 'set_output', SetOutput, index=1, value=1).success
            assert not call(c, 'read_input', ReadInput).success
            handle = wait(c, a.send_goal_async(goal(now())))
            assert handle.accepted and received.wait(3)
            if not disconnect:
                assert not wait(c, a.send_goal_async(goal(now()))).accepted
                assert not call(c, 'get_outputs', GetOutputs).success
                assert wait(c, handle.cancel_goal_async()).goals_canceling
            reply = wait(c, handle.get_result_async())
            assert reply.status == (GoalStatus.STATUS_ABORTED if disconnect
                                    else GoalStatus.STATUS_CANCELED)
            assert driver.failed and not reply.result.verified
            assert not wait(c, a.send_goal_async(goal(now()))).accepted
        thread.join(4)
        assert not thread.is_alive()
        assert sum(cmd.startswith('G1 ') for cmd in trace) == 1
        assert trace.count('Motion:Stop') == int(not disconnect)
        assert not any(cmd.startswith(('M7 ', 'M3 ')) for cmd in trace)
