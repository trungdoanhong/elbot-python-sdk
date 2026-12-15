"""Protocol fixture. Deliberately has no serial dependency or kinematics."""
import time


class Simulator:
    def __init__(self):
        self.buffer = bytearray()
        self.outputs = [[('Digital', 0)] * size for size in (8, 2)]
        self.jog = None
        self.pose = [450., 120., 300., 180., 0., 90.]
        self.joints = [10., -20., 35., 0., 15., 45.]

    def close(self):
        self.buffer.clear()

    def read(self, size):
        if self.jog and not self.buffer:
            time.sleep(.005)
        data = bytes(self.buffer[:size])
        del self.buffer[:size]
        return data

    def write(self, frame):
        reply = self.respond(frame.decode('ascii').strip())
        if reply is not None:
            self.buffer.extend((reply + '\r\n').encode('ascii'))
        return len(frame)

    def respond(self, cmd):
        def csv(values):
            return ','.join(f'{x:.4f}' if isinstance(x, float) else str(x) for x in values)
        fixed = {
            'IsElbot': 'YesElbot', 'FirmwareVersion': 'FirmwareVersion:1.00',
            'ROBOTMODEL': 'MODEL:ELBOT-SIM', 'G90': 'Ok', 'M431': 'Map:OFF',
            'Motion:Stop': 'Motion:Stopping\nMotion:Stopped',
            'M463': ('MotorState:axes=6 status_words=[' + csv(['0x27']*6) +
                     '] valid=[1,1,1,1,1,1] fault=0 maintenance_disabled=0 config_pending=0 '
                     'estop_latched=0 estop_pressed=0 motion_stop=0 robot_stop=0 busy=0'),
            'M433': ('KinematicFrames:BEGIN\nKinematicContract:1\nJointLimits:' +
                     csv([-180]*6) + ';' + csv([180]*6) + '\nKinematicFrames:END'),
            'PositionOffset': csv(self.pose),
        }
        if cmd in fixed:
            return fixed[cmd]
        if cmd in ('State', 'State:Settled'):
            return cmd + ':' + csv(self.joints) + ';' + csv(self.pose)
        if cmd.startswith(('M3 ', 'M4 ')):
            code, channel, value, tool = cmd.split()
            mode = 'Digital' if channel[0] == 'D' else ('Analog' if code == 'M3' else 'Analog16')
            self.outputs[int(tool[1])][int(channel[1])] = (mode, int(value[1:]))
            return 'Ok'
        if cmd.startswith('M10 '):
            tool = int(cmd[-1])
            prefix = 'TD' if tool else 'D'
            return '\n'.join(f'{prefix}{i}:{mode}:{value}'
                             for i, (mode, value) in enumerate(self.outputs[tool]))
        if cmd == 'Jog:State':
            return 'Jog:State ACTIVE' if self.jog else 'Jog:State IDLE'
        if cmd.startswith('Jog:Start '):
            _, kind, selector, rate = cmd.split()
            if kind == 'T0':
                target, i = self.joints, int(selector[1])
            else:
                target, i = self.pose, 'XYZABC'.index(rate[0])
            self.jog = (time.monotonic(), target, i, float(rate[1:]))
            return 'Jog:Started'
        if cmd == 'Jog:Heartbeat':
            return None
        if cmd == 'Jog:Stop':
            if self.jog is None:
                return 'Jog:Stopped IDLE'
            start, target, i, velocity = self.jog
            self.jog = None
            target[i] = round(target[i] + velocity * (time.monotonic() - start), 4)
            return 'Jog:Stopping\nJog:Stopped USER'
        if cmd.startswith('M7 '):
            _, channel, board = cmd.split()
            return ('T' if board == 'T1' else '') + channel + (' V2048' if channel[0]=='A' else ' V1')
        if cmd.startswith(('G1 ', 'G7 ')):
            fields = {s[0]: float(s[1:]) for s in cmd.split()[1:]}
            if cmd.startswith('G1 '):
                self.pose[:3] = [fields[k] for k in 'XYZ']
            else:
                self.joints[:] = [fields[k] for k in 'XYZWUR']
            return 'Ok'
        return 'Unknown:Gcode!'
