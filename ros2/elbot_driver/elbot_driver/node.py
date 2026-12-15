"""ELBOT ROS 2 bridge. One SDK session, one in-flight operation."""
import math
import signal
import threading
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState

from elbot import ElbotError, Robot
from elbot_interfaces.action import Move
from elbot_interfaces.srv import GetOutputs, ReadInput, SetOutput

from .core import NAMES, fresh, motion, quaternion, write


class Cancellation:
    def __init__(self, handle, stopping):
        self.handle = handle
        self.stopping = stopping

    def is_set(self):
        return self.handle.is_cancel_requested or self.stopping.is_set()


class Driver(Node):
    def __init__(self):
        super().__init__('elbot_driver')

        def param(name, default):
            return self.declare_parameter(name, default, ParameterDescriptor(read_only=True)).value

        self.transport = param('transport', 'sim')
        self.sim = self.transport == 'sim'
        self.motion = param('allow_motion', False)
        self.io = param('allow_io', False)
        model = param('expected_model', '')
        device = param('device', '')
        host = param('host', '')
        port = param('port', 23)
        rate = param('rate_hz', 5.0)
        self.frame = param('frame_id', 'elbot_base')
        if not 0.5 <= rate <= 20 or not self.frame or self.frame.startswith('/'):
            raise ValueError('Expected 0.5..20 Hz and a relative frame_id')
        if self.sim:
            if device or host:
                raise ValueError('Select usb or ethernet before specifying an address')
            self.robot = Robot.simulated()
        else:
            options = dict(allow_motion=self.motion, allow_io=self.io, expected_model=model or None)
            if self.transport == 'usb' and device and not host:
                self.robot = Robot(device, **options)
            elif self.transport == 'ethernet' and host and not device:
                self.robot = Robot.ethernet(host, port, **options)
            else:
                raise ValueError('Use sim, usb with device, or ethernet with host')

        self.stopping = threading.Event()
        self.failed = False
        self.operation = threading.Lock()
        self.reserved = threading.Lock()
        self.joints = self.create_publisher(JointState, 'joint_states', 1)
        self.pose = self.create_publisher(PoseStamped, 'elbot/pose', 1)
        self.status = self.create_publisher(DiagnosticArray, 'diagnostics', 1)
        self.group = ReentrantCallbackGroup()
        for cls, name in [(GetOutputs, 'get_outputs'), (ReadInput, 'read_input'),
                          (SetOutput, 'set_output')]:
            self.create_service(cls, 'elbot/' + name, self.service, callback_group=self.group)
        self.server = ActionServer(
            self, Move, 'elbot/move', self.execute, goal_callback=self.admit,
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=self.group)
        self.robot.connect()
        self.next_check = 0
        self.timer = self.create_timer(1 / rate, self.poll)
        self.get_logger().info(f'{self.robot.model} via {self.transport}, '
                               f'motion={self.motion}, io={self.io}')

    def diagnostic(self, error=''):
        data = DiagnosticArray()
        data.header.stamp = self.get_clock().now().to_msg()
        item = DiagnosticStatus(name=self.get_fully_qualified_name(), hardware_id=self.robot.model)
        item.level = DiagnosticStatus.ERROR if error else DiagnosticStatus.OK
        item.message = error or 'Ready'
        item.values = [KeyValue(key=k, value=str(v)) for k, v in (
            ('transport', self.transport), ('firmware', self.robot.firmware),
            ('allow_motion', self.motion), ('allow_io', self.io))]
        data.status = [item]
        self.status.publish(data)

    def fail(self, error):
        # The SDK closes after protocol faults. Never reconnect or replay commands.
        self.failed = True
        self.robot.disconnect()
        self.get_logger().error(str(error))
        self.diagnostic(str(error))

    def publish(self, state):
        stamp = self.get_clock().now().to_msg()
        msg = JointState()
        msg.header.stamp = stamp
        msg.name = NAMES
        msg.position = list(map(math.radians, state.joints))
        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = self.frame
        xyz = pose.pose.position
        xyz.x, xyz.y, xyz.z = (x / 1000 for x in state.pose[:3])
        q = pose.pose.orientation
        q.x, q.y, q.z, q.w = quaternion(*state.pose[3:])
        self.joints.publish(msg)
        self.pose.publish(pose)

    def poll(self):
        if self.failed:
            if time.monotonic() >= self.next_check:
                self.next_check = time.monotonic() + 1
                self.diagnostic('Session closed. Check controller and restart the driver.')
            return
        if self.stopping.is_set() or self.reserved.locked() or not self.operation.acquire(False):
            return
        try:
            self.publish(self.robot.get_state())
            if time.monotonic() >= self.next_check:
                self.next_check = time.monotonic() + 1
                self.diagnostic(', '.join(self.robot.get_motors().issues))
        except ElbotError as exc:
            self.fail(exc)
        finally:
            self.operation.release()

    def current(self, request):
        return self.sim or fresh(time.time_ns(), request.stamp)

    def service(self, req, res):
        if self.failed or self.stopping.is_set():
            res.message = 'Session closed'
            return res
        if self.reserved.locked() or not self.operation.acquire(False):
            res.message = 'Busy'
            return res
        try:
            if isinstance(req, GetOutputs.Request):
                registers = self.robot.get_outputs(tool=req.tool)
                res.modes = [reg.mode for reg in registers]
                res.values = [reg.value for reg in registers]
            elif isinstance(req, ReadInput.Request):
                if self.transport == 'ethernet':
                    raise ValueError('M7 requires USB')
                if req.analog and req.tool:
                    raise ValueError('Analog inputs are on the board')
                res.value = (self.robot.read_analog(req.index) if req.analog else
                             int(self.robot.read_input(req.index, tool=req.tool)))
            else:
                if not self.io or not self.current(req):
                    raise ValueError('Output disabled or stale timestamp')
                res.value = write(self.robot, req).value
            res.success = True
            res.message = 'OK'
        except ValueError as exc:
            res.message = str(exc)
        except ElbotError as exc:
            self.fail(exc)
            res.message = str(exc)
        finally:
            self.operation.release()
        return res

    def admit(self, req):
        if not self.motion or self.failed or self.stopping.is_set() or not self.current(req):
            return GoalResponse.REJECT
        try:
            motion(req.kind, req.target, req.speed, req.acceleration, req.jerk)
        except ValueError:
            return GoalResponse.REJECT
        if not self.reserved.acquire(False):
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def execute(self, handle):
        try:
            with self.operation:
                return self.move(handle)
        finally:
            self.reserved.release()

    def move(self, handle):
        req = handle.request
        cancel = Cancellation(handle, self.stopping)
        if self.failed or cancel.is_set() or not self.current(req):
            if handle.is_cancel_requested:
                handle.canceled()
            else:
                handle.abort()
            return Move.Result(message='Not sent')
        args, profile = motion(req.kind, req.target, req.speed, req.acceleration, req.jerk)
        command = self.robot.move_joints if req.kind == Move.Goal.JOINTS else self.robot.move_linear
        handle.publish_feedback(Move.Feedback(phase='Checking drives and endpoint'))
        try:
            state = command(args, **profile, cancel=cancel)
        except ElbotError as exc:
            self.fail(exc)
            if handle.is_cancel_requested and str(exc) in (
                    'Motion:Stopped', 'Cancelled before sending', 'Cancelled before G90'):
                handle.canceled()
            else:
                handle.abort()
            return Move.Result(message=str(exc))
        self.publish(state)
        endpoint = (list(map(math.radians, state.joints)) if req.kind == Move.Goal.JOINTS
                    else [v / 1000 for v in state.pose[:3]])
        handle.succeed()
        return Move.Result(verified=True, message='Endpoint verified', endpoint=endpoint)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    executor = MultiThreadedExecutor(num_threads=4)
    try:
        node = Driver()
        executor.add_node(node)
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, lambda *_: node.stopping.set())
        while rclpy.ok() and not node.stopping.is_set():
            executor.spin_once(timeout_sec=.1)
    finally:
        if node:
            node.stopping.set()
            node.timer.cancel()
            # Let the SDK finish its stop exchange while ROS can still send results.
            while rclpy.ok() and (node.reserved.locked() or node.operation.locked()):
                executor.spin_once(timeout_sec=.05)
            executor.remove_node(node)
            if rclpy.ok():
                executor.spin_once(timeout_sec=.1)
        executor.shutdown()
        if node:
            node.robot.disconnect()
            node.server.destroy()
            node.destroy_node()
        rclpy.try_shutdown()
