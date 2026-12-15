"""Integration over a POSIX pseudo-terminal, never a hardware device."""
import os
import select
import threading
import unittest
from elbot import Robot, ElbotError, ReplyTimeout, JogHold, Output

READY = ('MotorState:axes=6 status_words=[0x1637,0x1637,0x1637,0x1637,0x1637,0x1637] '
         'valid=[1,1,1,1,1,1] fault=0 maintenance_disabled=0 config_pending=0 '
         'estop_latched=0 estop_pressed=0 motion_stop=0 robot_stop=0 busy=0')
START = [('IsElbot','YesElbot'),('FirmwareVersion','FirmwareVersion:1.00'),('ROBOTMODEL','MODEL:ELBOT-V1')]
POSE = '10,-20,35,0,15,45;450,120,300,180,0,90'
SETTLED = 'State:Settled:' + POSE
MOVE = [('M463',READY), ('State:Settled',SETTLED), ('M431','Map:OFF'),
        ('PositionOffset',POSE.split(';')[1]), ('G90','Ok')]
CMD = 'G1 X455 Y120 Z300 F10 A50 J500 S0 E0'


@unittest.skipUnless(os.name == 'posix', 'requires a pseudo-terminal')
class WireTest(unittest.TestCase):
    def session(self, script, io=False):
        master, slave = os.openpty()
        self.addCleanup(os.close, slave)
        errors = []

        def serve():
            try:
                for command, response in START + script:
                    buf = bytearray()
                    while not buf.endswith(b'\n'):
                        if not select.select([master], [], [], 3)[0]:
                            raise AssertionError('No request: ' + command)
                        buf.extend(os.read(master, 256))
                    self.assertEqual(buf, (command+'\n').encode())
                    if response is None:
                        return
                    data = (response+'\r\n').encode()
                    for i in range(0, len(data), 3):
                        os.write(master, data[i:i+3])
                self.assertFalse(select.select([master],[],[],.25)[0], 'Unexpected extra command')
            except Exception as exc:
                errors.append(exc)
            finally:
                os.close(master)

        worker = threading.Thread(target=serve)
        worker.start()

        def check():
            worker.join(5)
            self.assertFalse(worker.is_alive())
            if errors:
                raise errors[0]
        self.addCleanup(check)
        return Robot(os.ttyname(slave), allow_motion=True, allow_io=io, expected_model='ELBOT-V1')

    def move(self, robot):
        return robot.move_linear((455,120,300),speed=10,acceleration=50,jerk=500,timeout=.15)

    def test_sensor(self):
        with self.session([('State','I1 V1\nState:'+POSE),('M7 I0 T0','I0 V0')]) as r:
            self.assertEqual(r.get_position()[0],450)
            self.assertFalse(r.read_input(0))

    def test_analog_write(self):
        report = 'D0:Analog16:32768\n' + '\n'.join(f'D{i}:Digital:0' for i in range(1,8))
        script = [('M463', READY), ('M4 P0 W32768 T0', 'Ok'), ('M10 T0', report)]
        with self.session(script, io=True) as r:
            self.assertEqual(r.write_analog(0, 32768, bits=16), Output('Analog16', 32768))

    def test_tool_jog(self):
        idle = ('Jog:State', 'Jog:State IDLE')
        ready = ('M463', READY)
        settled = ('State:Settled', SETTLED)
        script = [ready, settled, idle, ('Jog:Start T1 F1 X-3','Jog:Started\nJog:Info SPEED_REDUCED'),
                  ('Jog:Stop','Jog:Stopping\nJog:Stopped USER'), idle, settled, ready]
        with self.session(script) as r:
            hold = JogHold()
            hold.refresh()
            self.assertEqual(r.jog_cartesian('X', -3, frame='tool', duration=.05, hold=hold).pose[0], 450)

    def test_motion(self):
        with self.session(MOVE+[(CMD,'Ok'),('State:Settled',SETTLED.replace('450','455')),('M463',READY)]) as r:
            self.assertEqual(self.move(r).pose[0],455)

    def test_timeout_without_retry(self):
        with self.session(MOVE+[(CMD,'')]) as r, self.assertRaises(ReplyTimeout):
            self.move(r)

    def test_unplug(self):
        with self.session([('M463',None)]) as r, self.assertRaises(ElbotError):
            r.get_motors()
