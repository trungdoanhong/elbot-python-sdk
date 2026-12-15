"""Single-owner synchronous USB and Ethernet client."""
import math
from typing import Tuple
import os
import re
import time
from contextlib import contextmanager
from threading import Lock

from . import _jog
from ._ethernet import Ethernet
from ._protocol import (Output, ElbotError, ReplyTimeout, MotionError, State, Motors,
                        motors, number, pair, rotation_error, vector)
from ._sim import Simulator


class Robot:
    def __init__(self, port: str, *, allow_motion=False, allow_io=False, expected_model=None):
        if not isinstance(port, str) or not port.strip():
            raise ValueError('Specify a serial port')
        if type(allow_motion) is not bool or type(allow_io) is not bool:
            raise ValueError('allow_motion and allow_io must be bools')
        if (allow_motion or allow_io) and (not isinstance(expected_model, str) or not expected_model.strip()):
            raise ValueError('Specify expected_model for motion or I/O writes')
        self._port = port
        self._tcp = None
        self._allow_io = allow_io
        self._allow_motion = allow_motion
        self._expected = expected_model
        self._simulation = False
        self._io = None
        self._lock = Lock()
        self.model = self.firmware = None

    @classmethod
    def simulated(cls):
        robot = cls('offline', allow_motion=True, allow_io=True, expected_model='ELBOT-SIM')
        robot._simulation = True
        return robot

    @classmethod
    def ethernet(cls, host: str, port: int = 23, *, allow_motion=False, allow_io=False,
                 expected_model=None):
        """Connect via the native ASCII TCP server on a trusted controller LAN."""
        if not isinstance(host, str) or not host or any(c.isspace() or c in '/\\\x00' for c in host):
            raise ValueError('Specify a TCP host')
        if type(port) is not int or not 1 <= port <= 65535:
            raise ValueError('Invalid TCP port')
        robot = cls(host, allow_motion=allow_motion, allow_io=allow_io,
                    expected_model=expected_model)
        robot._tcp = (host, port)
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
            elif self._tcp:
                self._io = Ethernet(*self._tcp)
            else:
                import serial
                options = {'exclusive': True} if os.name == 'posix' else {}
                self._io = serial.Serial(self._port, 115200, timeout=.025, write_timeout=.2, **options)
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

    def _lines(self, command, timeout=3, cancel=None, tick=None):
        if cancel is not None and cancel.is_set():
            raise MotionError('Cancelled before sending')
        self._write(command)
        deadline = time.monotonic() + timeout
        buf = bytearray()
        stopping = False
        while time.monotonic() < deadline:
            if tick is not None:
                tick()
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
            if tick is None and line.startswith('Jog:Rejected'):
                raise MotionError(line)
            if line.startswith(('Unknown:', 'Delta:', 'DriveFault:', 'DriveRecoverFail:',
                                'SERVO:ERROR')):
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
            if self._tcp:
                raise ElbotError('M7 input reports require USB on this firmware')
            channel = ('TI' if tool else 'I') + str(index)
            return self._request(f'M7 I{index} T{int(tool)}', channel + ' V[01]').endswith('1')

    def read_analog(self, index: int) -> int:
        if type(index) is not int or index not in (0, 1):
            raise ValueError('Expected analog input 0 or 1')
        with self._session():
            if self._tcp:
                raise ElbotError('M7 input reports require USB on this firmware')
            line = self._request(f'M7 A{index} T0', f'A{index} V[0-9]{{1,4}}')
            raw = int(line.split(' V')[1])
            if raw > 4095:
                raise ElbotError('Invalid ADC sample')
            return raw

    def _outputs(self, tool):
        prefix = 'TD' if tool else 'D'
        result = []
        for line in self._lines(f'M10 T{int(tool)}'):
            if re.fullmatch(r'(TI|I|A)\d+ V\d+', line):
                continue
            index = len(result)
            match = re.fullmatch(f'{prefix}{index}:(Digital|Analog|Analog16):([0-9]{{1,5}})', line)
            if not match:
                raise ElbotError('Unexpected output report: ' + line)
            mode, raw = match.groups()
            maximum = {'Digital': 1, 'Analog': 255, 'Analog16': 65535}[mode]
            if int(raw) > maximum or (mode != 'Digital' and (tool or index >= 2)):
                raise ElbotError('Invalid output register: ' + line)
            result.append(Output(mode, int(raw)))
            if len(result) == (2 if tool else 8):
                return tuple(result)

    def get_outputs(self, *, tool=False) -> Tuple[Output, ...]:
        """Read M10 in channel order. This does not sense physical loads."""
        if type(tool) is not bool:
            raise ValueError('tool must be a bool')
        with self._session():
            return self._outputs(tool)

    def _set_output(self, command, tool, index, expected):
        if not self._allow_io:
            raise ElbotError('Output writes require allow_io=True')
        with self._session():
            self._check_drives()
            self._request(command, 'Ok')
            actual = self._outputs(tool)[index]
            if actual != expected:
                raise ElbotError(f'Output readback mismatch: expected {expected}, got {actual}')
            return actual

    def write_output(self, index: int, on: bool, *, tool=False) -> Output:
        """Set a board or tool digital output and verify its register."""
        if type(tool) is not bool or type(index) is not int or not 0 <= index < (2 if tool else 8):
            raise ValueError('Invalid digital output')
        if type(on) is not bool:
            raise ValueError('on must be a bool')
        return self._set_output(f'M3 D{index} W{int(on)} T{int(tool)}', tool, index,
                                Output('Digital', int(on)))

    def write_analog(self, index: int, value: int, *, bits=8) -> Output:
        """Write a raw board P0/P1 count and verify M10 slot 0/1."""
        if type(index) is not int or index not in (0, 1):
            raise ValueError('Expected analog output 0 or 1')
        if type(bits) is not int or bits not in (8, 16):
            raise ValueError('Expected 8 or 16 bits')
        if type(value) is not int or not 0 <= value < (1 << bits):
            raise ValueError('Invalid analog output value')
        code, mode = ('M3', 'Analog') if bits == 8 else ('M4', 'Analog16')
        return self._set_output(f'{code} P{index} W{value} T0', False, index, Output(mode, value))

    def jog_joint(self, joint: int, velocity, *, duration, hold=None, cancel=None) -> State:
        """Jog J1..J6 in signed degrees/s for up to 2 s. Set cancel to stop early."""
        return self._run_jog(_jog.start_command(True, joint, velocity, None), duration, hold, cancel)

    def jog_cartesian(self, axis: str, velocity, *, duration, frame='base', hold=None, cancel=None) -> State:
        """Single axis in base or tool frame. XYZ in mm/s, ABC in degrees/s."""
        return self._run_jog(_jog.start_command(False, axis, velocity, frame), duration, hold, cancel)

    def _run_jog(self, command, duration, hold, cancel):
        if hold is not None and not isinstance(hold, _jog.JogHold):
            raise ValueError('Expected a JogHold')
        if not self._allow_motion:
            raise MotionError('Motion requires allow_motion=True')
        if hold is None and not self._simulation:
            raise MotionError('Hardware Jog requires a JogHold')
        if type(duration) not in (int, float) or not .05 <= duration <= 2:
            raise ValueError('Jog duration must be 0.05 to 2 seconds')
        with self._session():
            self._check_drives()
            self._state(True)
            self._request('Jog:State', 'Jog:State IDLE')
            _jog.run(self, command, duration, cancel, hold)
            self._request('Jog:State', 'Jog:State IDLE')
            after = self._state(True)
            self._check_drives()
            return after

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
