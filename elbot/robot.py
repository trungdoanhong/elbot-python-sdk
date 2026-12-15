"""Single-owner synchronous USB client."""
import math
import os
import re
import time
from contextlib import contextmanager
from threading import Lock

from ._protocol import (ElbotError, ReplyTimeout, MotionError, State, Motors,
                        motors, number, pair, rotation_error, vector)
from ._sim import Simulator


class Robot:
    def __init__(self, port: str, *, allow_motion=False, expected_model=None):
        if not isinstance(port, str) or not port.strip():
            raise ValueError('Specify a serial port')
        if type(allow_motion) is not bool:
            raise ValueError('allow_motion must be a bool')
        if allow_motion and (not isinstance(expected_model, str) or not expected_model.strip()):
            raise ValueError('Specify expected_model for motion')
        self._port = port
        self._allow_motion = allow_motion
        self._expected = expected_model
        self._simulation = False
        self._io = None
        self._lock = Lock()
        self.model = self.firmware = None

    @classmethod
    def simulated(cls):
        robot = cls('offline', allow_motion=True, expected_model='ELBOT-SIM')
        robot._simulation = True
        return robot

    @staticmethod
    def ports():
        from serial.tools.list_ports import comports
        return sorted(port.device for port in comports())

    def __enter__(self):
        return self.connect()

    def __exit__(self, *args):
        self.disconnect()

    def _close(self):
        stream, self._io = self._io, None
        if stream is not None:
            stream.close()

    def disconnect(self):
        with self._lock:
            self._close()

    @contextmanager
    def _session(self, opening=False):
        if not self._lock.acquire(blocking=False):
            raise ElbotError('Another operation is active')
        try:
            if opening == (self._io is not None):
                raise ElbotError('Already connected' if opening else 'Not connected')
            try:
                yield
            except BaseException as exc:
                self._close()
                if isinstance(exc, (OSError, UnicodeError)):
                    raise ElbotError(str(exc)) from exc
                raise
        finally:
            self._lock.release()

    def connect(self):
        with self._session(opening=True):
            self.model = self.firmware = None
            if self._simulation:
                self._io = Simulator()
            else:
                import serial
                options = {'exclusive': True} if os.name == 'posix' else {}
                self._io = serial.Serial(self._port, 115200, timeout=.05, write_timeout=1, **options)
            self._request('IsElbot', 'YesElbot')
            self._request('FirmwareVersion', 'FirmwareVersion:1.00')
            self.firmware = '1.00'
            self.model = self._request('ROBOTMODEL', r'MODEL:[ -~]+')[6:]
            if not self.model.strip() or (self._expected is not None and self.model != self._expected):
                raise ElbotError('Unexpected model: ' + self.model)
        return self

    def _write(self, command):
        frame = (command + '\n').encode('ascii')
        if len(frame) > 256 or self._io.write(frame) != len(frame):
            raise ElbotError('Incomplete write')

    def _lines(self, command, timeout=3, cancel=None):
        if cancel is not None and cancel.is_set():
            raise MotionError('Cancelled before sending')
        self._write(command)
        deadline = time.monotonic() + timeout
        buf = bytearray()
        stopping = False
        while time.monotonic() < deadline:
            if not stopping and cancel is not None and cancel.is_set():
                self._write('Motion:Stop')
                stopping = True
                deadline = time.monotonic() + 5
            byte = self._io.read(1)
            if byte != b'\n':
                buf.extend(byte)
                if len(buf) > 2048:
                    raise ElbotError('Oversized reply')
                continue
            line = buf.decode('ascii').rstrip('\r')
            buf.clear()
            if not line:
                continue
            if line.startswith(('Unknown:', 'Delta:', 'DriveFault:', 'DriveRecoverFail:',
                                'SERVO:ERROR', 'Jog:Rejected')):
                raise ElbotError(line)
            if stopping:
                if line == 'Motion:Stopped':
                    raise MotionError(line)
                continue
            if line.startswith('Position:'):
                vector(line[9:])
                continue
            yield line
        raise ReplyTimeout('Stop unconfirmed' if stopping else 'No reply: ' + command)

    def _request(self, command, pattern, **options):
        for line in self._lines(command, **options):
            if re.fullmatch(pattern, line):
                return line
            if not re.fullmatch(r'(TI|I|A)\d+ V\d+', line):
                raise ElbotError('Unexpected reply: ' + line)

    def _state(self, settled):
        name = 'State:Settled' if settled else 'State'
        line = self._request(name, name + r':[0-9+.,;\-]+')
        return State(*pair(line[len(name)+1:]))

    def get_state(self, *, settled=False) -> State:
        with self._session():
            return self._state(settled)

    def get_position(self):
        return self.get_state().pose

    def get_joint_angles(self):
        return self.get_state().joints

    def _motors(self):
        diagnostics = []
        for line in self._lines('M463'):
            if line.startswith('MotorState:'):
                return motors(line, diagnostics)
            if line.startswith('MotorDiag:') and len(diagnostics) < 6:
                diagnostics.append(line)
            elif not re.fullmatch(r'(TI|I|A)\d+ V\d+', line):
                raise ElbotError('Unexpected M463 reply: ' + line)

    def get_motors(self) -> Motors:
        with self._session():
            return self._motors()

    def _limits(self):
        started = contract = False
        limits = None
        for line in self._lines('M433'):
            if line == 'KinematicFrames:BEGIN' and not started:
                started = True
            elif not started:
                raise ElbotError('Missing M433 header')
            elif line == 'KinematicContract:1':
                contract = True
            elif line.startswith('JointLimits:') and limits is None:
                limits = pair(line.split(':', 1)[1])
            elif line == 'KinematicFrames:END':
                if not contract or not limits or any(a >= b for a,b in zip(*limits)):
                    raise ElbotError('Invalid joint limits')
                return limits
            elif not re.fullmatch(r'(T_PRE|T_POST|[0-3]|DH_A|DH_D|DH_ALPHA_DEG|DH_OFFSET_DEG|JointDirection|JointPositionResolutionDeg):[0-9+.,\-]*', line):
                raise ElbotError('Unexpected M433 reply: ' + line)

    def get_joint_limits(self):
        with self._session():
            return self._limits()

    def read_input(self, index: int, *, tool=False) -> bool:
        if type(tool) is not bool or type(index) is not int or not 0 <= index < (2 if tool else 10):
            raise ValueError('Invalid digital input')
        with self._session():
            channel = ('TI' if tool else 'I') + str(index)
            return self._request(f'M7 I{index} T{int(tool)}', channel + ' V[01]').endswith('1')

    def read_analog(self, index: int) -> int:
        if type(index) is not int or index not in (0, 1):
            raise ValueError('Expected analog input 0 or 1')
        with self._session():
            line = self._request(f'M7 A{index} T0', f'A{index} V[0-9]{{1,4}}')
            raw = int(line.split(' V')[1])
            if raw > 4095:
                raise ElbotError('Invalid ADC sample')
            return raw

    def move_linear(self, xyz, *, speed, acceleration, jerk, timeout=30, cancel=None) -> State:
        """Absolute XYZ in mm, hold tool orientation. Zero offsets required."""
        return self._move('G1', xyz, speed, acceleration, jerk, timeout, cancel)

    def move_joints(self, angles, *, speed, acceleration, jerk, timeout=30, cancel=None) -> State:
        """Absolute J1 to J6 in degrees."""
        return self._move('G7', angles, speed, acceleration, jerk, timeout, cancel)

    def _check_drives(self):
        issues = self._motors().issues
        if issues:
            raise MotionError(', '.join(issues))

    def _move(self, code, values, speed, acceleration, jerk, timeout, cancel):
        if not self._allow_motion:
            raise MotionError('Read-only session')
        linear = code == 'G1'
        keys = 'XYZ' if linear else 'XYZWUR'
        if not isinstance(values, (tuple, list)) or len(values) != len(keys):
            raise ValueError('Supply all axes: ' + keys)
        target = [number(v, 10000) for v in values]
        goal = tuple(map(float, target))
        profile = [number(v, m, True) for v,m in zip((speed, acceleration, jerk), (4000,60000,6000000))]
        if type(timeout) not in (float,int) or not .1 <= timeout <= 3600:
            raise ValueError('Invalid timeout')
        words = [k+v for k,v in zip(keys+'FAJ', target+profile)]
        cmd = ' '.join([code, *words, 'S0', 'E0'])
        with self._session():
            self._check_drives()
            before = self._state(True)
            if linear:
                self._request('M431', 'Map:OFF')
                offset_pose = vector(self._request('PositionOffset', r'[0-9+.,\-]+'))
                if any(abs(x-y) > .05 for x,y in zip(offset_pose, before.pose)):
                    raise MotionError('Check offsets and reference frame')
                if math.dist(goal, before.pose[:3]) < .1:
                    raise MotionError('Translation below 0.1 mm')
            else:
                low, high = self._limits()
                if any(not a <= x <= b for a,x,b in zip(low,goal,high)):
                    raise MotionError('Target outside joint limits')
            if cancel is not None and cancel.is_set():
                raise MotionError('Cancelled before G90')
            self._request('G90', 'Ok')
            self._request(cmd, 'Ok', timeout=timeout, cancel=cancel)
            after = self._state(True)
            self._check_drives()
            if linear:
                error = math.dist(goal, after.pose[:3])
                tilt = rotation_error(before.pose[3:], after.pose[3:])
                if error > .1 or tilt > .1:
                    raise MotionError(f'Endpoint error: {error:.4f} mm, {tilt:.4f} deg')
            elif any(abs(x-y) > .1 for x,y in zip(goal, after.joints)):
                raise MotionError('Joint target mismatch')
            return after
