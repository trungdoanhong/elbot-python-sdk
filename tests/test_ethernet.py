"""Independent native TCP peer on a random loopback port."""
import socket
import threading
import unittest

from elbot import ElbotError, JogHold, MotionError, Output, Robot
from test_serial import START, SETTLED, READY, POSE


IDLE = ('Jog:State', 'Jog:State IDLE')
DRIVES = ('M463', READY)
STATE = ('State:Settled', SETTLED)
JOG = [DRIVES, STATE, IDLE, ('Jog:Start T0 N0 Q2', 'Jog:Started')]


class TCPTest(unittest.TestCase):
    def session(self, script, *, close_after=False, **options):
        server = socket.socket()
        server.settimeout(3)
        server.bind(('127.0.0.1', 0))
        server.listen(1)
        address = server.getsockname()
        errors = []

        def serve():
            try:
                with server, server.accept()[0] as conn, conn.makefile('rb') as stream:
                    conn.settimeout(3)
                    conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    for cmd, reply in START + script:
                        self.assertEqual(stream.readline(257), (cmd+'\n').encode())
                        if reply is None:
                            return
                        if reply:
                            frame = (reply+'\r\n').encode()
                            conn.sendall(frame[:2])
                            conn.sendall(frame[2:])
                    if not close_after:
                        self.assertEqual(stream.read(1), b'')
            except Exception as error:
                errors.append(error)

        thread = threading.Thread(target=serve)
        thread.start()

        def check():
            thread.join(5)
            self.assertFalse(thread.is_alive())
            if errors:
                raise errors[0]
        self.addCleanup(check)
        return Robot.ethernet(*address, expected_model='ELBOT-V1', **options)

    def test_addresses(self):
        for host, port in [('', 23), ('a\nb', 23), ('http://localhost', 80),
                           (None, 23), ('localhost', True), ('localhost', 65536), ('localhost', 0)]:
            with self.assertRaises(ValueError):
                Robot.ethernet(host, port)

    def test_read_only(self):
        with self.session([('State', 'State:'+POSE)]) as r:
            with self.assertRaises(ElbotError):
                r.write_output(0, False)
            with self.assertRaises(MotionError):
                r.jog_joint(1, 1, duration=.1)
            self.assertEqual(r.get_position()[0], 450)

    def test_no_input_command_on_tcp(self):
        for name in ('read_input', 'read_analog'):
            with self.session([]) as r, self.assertRaisesRegex(ElbotError, 'USB'):
                getattr(r, name)(0)

    def test_write(self):
        script = [DRIVES, ('M3 D1 W1 T1', 'Ok'), ('M10 T1', 'TD0:Digital:0\nTD1:Digital:1')]
        with self.session(script, allow_io=True) as r:
            self.assertEqual(r.write_output(1, True, tool=True), Output('Digital', 1))

    def test_jog(self):
        script = JOG + [('Jog:Stop','Jog:Stopping\nJog:Stopped USER'), IDLE, STATE, DRIVES]
        with self.session(script, allow_motion=True) as r:
            hold = JogHold()
            hold.refresh()
            self.assertEqual(r.jog_joint(1, 2, duration=.05, hold=hold).joints[0], 10)

    def test_disconnect(self):
        for script in (JOG[:-1] + [(JOG[-1][0], None)], JOG + [('Jog:Stop', None)]):
            with self.session(script, allow_motion=True) as r:
                hold = JogHold()
                hold.refresh()
                with self.assertRaises(ElbotError):
                    r.jog_joint(1, 2, duration=.05, hold=hold)
                with self.assertRaisesRegex(ElbotError, 'Not connected'):
                    r.get_state()

    def test_truncated_report(self):
        with self.session([('M10 T0', 'D0:Digital:0')], close_after=True) as r:
            # The controller sends one of eight slots, then disconnects.
            with self.assertRaises(ElbotError):
                r.get_outputs()
