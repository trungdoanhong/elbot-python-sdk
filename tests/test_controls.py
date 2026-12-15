"""No hardware required. Exercise failure paths as well as successful commands."""
import time
import unittest
from threading import Event
from unittest.mock import patch

from elbot import ElbotError, JogHold, MotionError, Output, Robot
from elbot._sim import Simulator


class Device(Simulator):
    def __init__(self, **replies):
        super().__init__()
        self.sent = []
        self.replies = replies

    def respond(self, cmd):
        self.sent.append(cmd)
        if cmd in self.replies:
            return self.replies[cmd]
        return super().respond(cmd)


def pressed():
    hold = JogHold()
    hold.refresh()
    return hold


class Controls(unittest.TestCase):
    def connect(self, device, motion=True, io=True):
        with patch('serial.Serial', return_value=device):
            robot = Robot('test', allow_motion=motion, allow_io=io,
                          expected_model='ELBOT-SIM').connect()
        self.addCleanup(robot.disconnect)
        return robot

    def test_permissions(self):
        for kwargs in (dict(allow_io=True), dict(allow_io=1), dict(allow_io=True, expected_model=' ')):
            with self.assertRaises(ValueError):
                Robot.ethernet('localhost', **kwargs)
        d = Device()
        with self.assertRaises(ElbotError):
            self.connect(d, io=False).write_output(0, True)
        with self.assertRaises(MotionError):
            self.connect(d, motion=False).jog_joint(1, 1, duration=.1, hold=pressed())
        with self.assertRaises(MotionError):
            self.connect(d).jog_joint(1, 1, duration=.1)
        self.assertFalse(any(s.startswith(('M3 ', 'Jog:Start')) for s in d.sent))

    def test_output_registers(self):
        d = Device()
        r = self.connect(d, motion=False)
        self.assertEqual(r.write_output(7, True), Output('Digital', 1))
        self.assertEqual(r.write_output(1, False, tool=True), Output('Digital', 0))
        self.assertEqual(r.write_analog(0, 255), Output('Analog', 255))
        self.assertEqual(r.write_analog(1, 65535, bits=16), Output('Analog16', 65535))
        self.assertEqual(r.write_analog(1, 0, bits=16), Output('Analog16', 0))
        self.assertEqual(r.write_output(0, False), Output('Digital', 0))
        self.assertEqual(len(r.get_outputs()), 8)
        self.assertEqual(len(r.get_outputs(tool=True)), 2)
        self.assertEqual([c for c in d.sent if c.startswith(('M3 ', 'M4 '))],
                         ['M3 D7 W1 T0','M3 D1 W0 T1','M3 P0 W255 T0','M4 P1 W65535 T0',
                          'M4 P1 W0 T0','M3 D0 W0 T0'])

    def test_bad_values_never_sent(self):
        d = Device()
        r = self.connect(d)
        for fn in [lambda: r.write_output(True, False), lambda: r.write_output(8, True),
                   lambda: r.write_output(0, 1), lambda: r.write_output(2, True, tool=True),
                   lambda: r.write_analog(2, 0), lambda: r.write_analog(1, 256),
                   lambda: r.write_analog(0, -1), lambda: r.write_analog(1, True),
                   lambda: r.write_analog(1, 65536, bits=16), lambda: r.write_analog(0, 1, bits=12),
                   lambda: r.jog_joint(0, 1, duration=.1), lambda: r.jog_joint(7, 1, duration=.1),
                   lambda: r.jog_joint(1, .000001, duration=.1),
                   lambda: r.jog_cartesian('X', 301, duration=.1),
                   lambda: r.jog_cartesian('A', -121, duration=.1),
                   lambda: r.jog_cartesian('X', 1, frame='bad', duration=.1),
                   lambda: r.jog_cartesian('XY', 1, duration=.1),
                   lambda: r.jog_cartesian('X', float('nan'), duration=.1)]:
            with self.assertRaises(ValueError):
                fn()
        for t in (.01, 2.1, float('inf'), True, None):
            with self.assertRaises(ValueError):
                r.jog_joint(1, 1, duration=t, hold=pressed())
        self.assertEqual(len(d.sent), 3)

    def test_invalid_readback(self):
        for line in ['TD0:Digital:0\nTD1:Digital:0', 'TD0:Analog:1', 'TD0:Digital:2',
                     'TD1:Digital:1', 'TD0:Digital:1\nTD0:Digital:1', 'Ok']:
            d = Device(**{'M10 T1':line})
            r = self.connect(d)
            with self.assertRaises(ElbotError):
                r.write_output(0, True, tool=True)
            self.assertEqual(d.sent.count('M3 D0 W1 T1'), 1)
            with self.assertRaises(ElbotError):
                r.get_state()

    def test_refused_output(self):
        for err in ['Unknown:Arc-managed output requires ARC:RUN', 'Delta:Stop', 'Bad']:
            d = Device(**{'M3 D1 W1 T0':err})
            with self.assertRaises(ElbotError):
                self.connect(d).write_output(1, True)
            self.assertNotIn('M10 T0', d.sent)
        d = Device(M463=Simulator().respond('M463').replace('fault=0','fault=1'))
        with self.assertRaises(MotionError):
            self.connect(d).write_output(1, True)
        self.assertNotIn('M3 D1 W1 T0', d.sent)

    def test_idle_and_hold(self):
        for hold in (JogHold(), pressed()):
            hold.release()
            hold.refresh()
            d = Device()
            with self.assertRaises(MotionError):
                self.connect(d).jog_joint(1, 1, duration=.1, hold=hold)
            self.assertNotIn('Jog:Start T0 N0 Q1', d.sent)
        d = Device(**{'Jog:State':'Jog:State ACTIVE'})
        with self.assertRaises(ElbotError):
            self.connect(d).jog_joint(1, 1, duration=.1, hold=pressed())
        self.assertNotIn('Jog:Stop', d.sent)

    def test_hold_expiry_and_no_reuse(self):
        d = Device()
        r = self.connect(d)
        hold = pressed()
        result = r.jog_joint(6, -2, duration=2, hold=hold)
        self.assertTrue(44 < result.joints[5] < 45)
        self.assertEqual(d.sent[-5:], ['Jog:Heartbeat','Jog:Stop','Jog:State','State:Settled','M463'])
        hold.refresh()
        with self.assertRaises(MotionError):
            r.jog_joint(6, -2, duration=.1, hold=hold)
        self.assertEqual(d.sent.count('Jog:Start T0 N5 Q-2'), 1)

    def test_cancel(self):
        cancel = Event()
        class Button(Device):
            def respond(self, cmd):
                if cmd.startswith('Jog:Start'):
                    cancel.set()
                return super().respond(cmd)
        d = Button()
        r = self.connect(d)
        r.jog_cartesian('A', 2, frame='tool', duration=1, hold=pressed(), cancel=cancel)
        self.assertIn('Jog:Start T1 F1 A2', d.sent)
        self.assertEqual(d.sent.count('Jog:Stop'), 1)
        self.assertNotIn('Jog:Heartbeat', d.sent)
        with self.assertRaises(MotionError):
            r.jog_joint(1, 1, duration=1, hold=pressed(), cancel=cancel)
        self.assertNotIn('Jog:Start T0 N0 Q1', d.sent)

    def test_unexpected_stop(self):
        cmd = 'Jog:Start T1 F0 Z-3'
        for reply in ('Jog:Rejected LIMIT','Jog:Started\nJog:Stopping\nJog:Stopped DEADMAN',
                      'Jog:Started\nJog:Stopped FAULT', 'Jog:Started\nJog:Stopped USER'):
            d = Device(**{cmd:reply})
            with self.assertRaises(MotionError):
                self.connect(d).jog_cartesian('Z', -3, duration=.1, hold=pressed())
            self.assertEqual(d.sent[-1], cmd)
        d = Device(**{'Jog:Stop':'Jog:Stopping\nJog:Stopped IDLE'})
        with self.assertRaises(MotionError):
            self.connect(d).jog_joint(1, 1, duration=.05, hold=pressed())

    def test_lag_stops_without_renewal(self):
        class Slow(Device):
            def respond(self, cmd):
                if cmd.startswith('Jog:Start'):
                    time.sleep(.27)
                return super().respond(cmd)
        d = Slow()
        with self.assertRaisesRegex(MotionError, 'delay'):
            self.connect(d).jog_joint(1, 1, duration=1, hold=pressed())
        self.assertEqual(d.sent[-1], 'Jog:Stop')
        self.assertNotIn('Jog:Heartbeat', d.sent)
