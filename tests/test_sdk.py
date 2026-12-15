import unittest
from threading import Event
from unittest.mock import patch
from elbot import Robot, ElbotError, MotionError, ReplyTimeout
from elbot._sim import Simulator
from elbot._protocol import rotation_error

PROFILE = dict(speed=10, acceleration=50, jerk=500)
TARGET = (455,120,300)


class Device(Simulator):
    def __init__(self, **override):
        super().__init__()
        self.override = override
        self.sent = []

    def respond(self, cmd):
        self.sent.append(cmd)
        return self.override[cmd] if cmd in self.override else super().respond(cmd)


class ClientTest(unittest.TestCase):
    def open(self, device, motion=True):
        with patch('serial.Serial', return_value=device):
            robot = Robot('mock', allow_motion=motion, expected_model='ELBOT-SIM').connect()
        self.addCleanup(robot.disconnect)
        return robot

    def test_simulation(self):
        with Robot.simulated() as robot:
            self.assertEqual(robot.read_analog(0),2048)
            self.assertTrue(robot.read_input(1,tool=True))
            self.assertEqual(robot.move_linear(TARGET, **PROFILE).pose[:3], TARGET)
            self.assertEqual(robot.move_joints([1,2,3,4,5,6], **PROFILE).joints[-1],6)
        with self.assertRaises(ElbotError):
            robot.get_state()

    def test_read_only(self):
        device = Device()
        r = self.open(device, False)
        with self.assertRaises(MotionError):
            r.move_linear(TARGET, **PROFILE)
        self.assertEqual(device.sent, ['IsElbot','FirmwareVersion','ROBOTMODEL'])
        with self.assertRaises(ValueError):
            Robot('mock',allow_motion=True)

    def test_identity(self):
        for field in ('IsElbot','FirmwareVersion','ROBOTMODEL'):
            with self.assertRaises(ElbotError):
                self.open(Device(**{field:'MODEL:wrong'}))

    def test_drive_blocks(self):
        line = Simulator().respond('M463')
        for bad in [line.replace('valid=[1','valid=[0'), line.replace('fault=0','fault=1'),
                    line.replace('busy=0','busy=1'), line.replace('0x27','0x00'),
                    'MotorDiag:axis=J2 result=TIMEOUT\n'+line, line[:-1]]:
            d = Device(M463=bad)
            with self.assertRaises(ElbotError):
                self.open(d).move_linear(TARGET,**PROFILE)
            self.assertNotIn('G90',d.sent)

    def test_frames(self):
        for d in [Device(M431='Map:ON'),Device(PositionOffset='451,120,300,180,0,90')]:
            with self.assertRaises(ElbotError):
                self.open(d).move_linear(TARGET,**PROFILE)
            self.assertNotIn('G90',d.sent)
        self.assertAlmostEqual(rotation_error((0,0,-180),(0,0,180)),0)

    def test_bounds(self):
        d = Device()
        r = self.open(d)
        for v in [float('nan'), float('inf'), True, '0\nG28', 98765432]:
            with self.assertRaises(ValueError):
                r.move_linear((v,120,300), **PROFILE)
        for i in (-1, True, 10, '0\nM3'):
            with self.assertRaises(ValueError):
                r.read_input(i)
        with self.assertRaises(MotionError):
            r.move_joints([181]*6, **PROFILE)
        self.assertNotIn('G90',d.sent)

    def test_stop_and_failure(self):
        cmd='G1 X455 Y120 Z300 F10 A50 J500 S0 E0'
        for line in ['Motion:Stopped\nOk','Unknown:G01 rejected','Ok','Delta:Stop']:
            d=Device(**{cmd:line})
            r=self.open(d)
            with self.assertRaises(ElbotError):
                r.move_linear(TARGET,**PROFILE)
            self.assertEqual(d.sent.count(cmd),1)
            with self.assertRaises(ElbotError):
                r.get_state()

    def test_cancel(self):
        cancel = Event()
        class Delayed(Device):
            def respond(self,cmd):
                if cmd.startswith('G1 '):
                    cancel.set()
                    return 'Ok'
                return super().respond(cmd)
        d=Delayed()
        with self.assertRaisesRegex(MotionError, 'Motion:Stopped'):
            self.open(d).move_linear(TARGET,cancel=cancel,**PROFILE)
        self.assertEqual(d.sent[-1],'Motion:Stop')

    def test_timeout(self):
        d=Device(State='')
        r=self.open(d)
        with patch('elbot.robot.time.monotonic',side_effect=[0,4]):
            with self.assertRaises(ReplyTimeout):
                r.get_state()
        self.assertEqual(d.sent.count('State'),1)

    def test_reports(self):
        r=self.open(Device(State='I0 V1\nPosition:1,2,3,4,5,6\nState:1,2,3,4,5,6;10,20,30,40,50,60'))
        self.assertEqual(r.get_position()[2],30)
        for bad in ['State:Settled:1,2,3,4,5,6;1,2,3,4,5,6','State:1;2','Unknown:error']:
            with self.assertRaises(ElbotError):
                self.open(Device(State=bad)).get_state()
