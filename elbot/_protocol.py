"""ELBOT 1.00, revision ba34c9f. All wire parsing is strict."""
from dataclasses import dataclass
import math
import re
from typing import Tuple


class ElbotError(Exception):
    """Communication, controller, interlock or endpoint failure."""


class ReplyTimeout(ElbotError):
    """No complete matching reply before the deadline."""


class MotionError(ElbotError):
    """Motion refused, interrupted or not verified."""


@dataclass(frozen=True)
class Output:
    """One M10 register. Values are raw controller counts."""
    mode: str
    value: int


@dataclass(frozen=True)
class State:
    joints: Tuple[float, ...]
    pose: Tuple[float, ...]


@dataclass(frozen=True)
class Motors:
    words: Tuple[int, ...]
    valid: Tuple[bool, ...]
    flags: Tuple[str, ...]
    diagnostics: Tuple[str, ...]

    @property
    def issues(self) -> Tuple[str, ...]:
        problems = list(self.flags) + list(self.diagnostics)
        for n, (valid, word) in enumerate(zip(self.valid, self.words), 1):
            if not valid:
                problems.append(f'J{n}: unknown')
            elif word & 0x006F != 0x0027:
                problems.append(f'J{n}: not operation enabled')
        return tuple(problems)


def vector(text):
    parts = text.split(',')
    if len(parts) != 6 or not all(re.fullmatch(r'[+-]?[0-9]+(?:\.[0-9]+)?', x) for x in parts):
        raise ElbotError('Expected six decimal values')
    values = tuple(map(float, parts))
    if not all(map(math.isfinite, values)):
        raise ElbotError('Non-finite measurement')
    return values


def pair(text):
    if text.count(';') != 1:
        raise ElbotError('Expected two vectors')
    return tuple(map(vector, text.split(';')))


def motors(line, diagnostics):
    fields = {}
    for token in line.removeprefix('MotorState:').split():
        name, sep, value = token.partition('=')
        if not sep or name in fields:
            raise ElbotError('Invalid motor report')
        fields[name] = value
    flags = ('fault', 'maintenance_disabled', 'config_pending', 'estop_latched',
             'estop_pressed', 'motion_stop', 'robot_stop', 'busy')
    if fields.get('axes') != '6' or any(fields.get(k) not in ('0', '1') for k in flags):
        raise ElbotError('Incomplete motor report')
    def array(key, pattern):
        value = fields.get(key, '')
        if not re.fullmatch(r'\[' + pattern + r'(?:,' + pattern + r'){5}\]', value):
            raise ElbotError('Invalid ' + key)
        return value[1:-1].split(',')
    return Motors(tuple(int(w, 16) for w in array('status_words', r'0x[0-9a-fA-F]{1,4}')),
                  tuple(v == '1' for v in array('valid', '[01]')),
                  tuple(k for k in flags if fields[k] == '1'), tuple(diagnostics))


def number(value, maximum, positive=False):
    if type(value) not in (int, float) or not -maximum <= value <= maximum:
        raise ValueError(f'Expected finite number within ±{maximum}')
    result = f'{value:.4f}'.rstrip('0').rstrip('.')
    if positive and float(result) <= 0:
        raise ValueError('Profile must be positive at four decimal places')
    return result


def rotation_error(a, b):
    def quat(angles):
        x, y, z = (math.radians(v) / 2 for v in angles)
        cx, cy, cz = map(math.cos, (x, y, z))
        sx, sy, sz = map(math.sin, (x, y, z))
        return (cx*cy*cz + sx*sy*sz, sx*cy*cz - cx*sy*sz,
                cx*sy*cz + sx*cy*sz, cx*cy*sz - sx*sy*cz)
    dot = sum(x*y for x, y in zip(quat(a), quat(b)))
    return math.degrees(2 * math.acos(min(1.0, abs(dot))))
