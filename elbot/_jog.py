"""Single-owner, time-limited Jog. Never renew motion from a background task."""
import re
from threading import Lock
import time

from ._protocol import MotionError, ReplyTimeout, number


class JogHold:
    """Single press. Refresh from a responsive foreground UI while held."""

    def __init__(self):
        self._lock = Lock()
        self._last = None
        self._used = self._released = False

    def refresh(self):
        """Call on press and every ~50 ms while pressed and focused."""
        with self._lock:
            now = time.monotonic()
            if self._last is not None and now - self._last >= .15:
                self._released = True
            if not self._released:
                self._last = now

    def release(self):
        """Latch release, e.g. on button-up, focus loss or UI shutdown."""
        with self._lock:
            self._released = True

    def _active(self, claim=False):
        with self._lock:
            if claim and self._used:
                return False
            self._used = True
            if self._last is None or time.monotonic() - self._last >= .15:
                self._released = True
            return not self._released


def start_command(joint, axis, velocity, frame):
    if joint:
        if type(axis) is not int or not 1 <= axis <= 6:
            raise ValueError('Expected joint 1 to 6')
        prefix = f'Jog:Start T0 N{axis - 1} Q'
    else:
        if type(axis) is not str or len(axis) != 1 or axis not in 'XYZABC':
            raise ValueError('Expected one of X, Y, Z, A, B, C')
        if frame not in ('base', 'tool'):
            raise ValueError('Expected base or tool')
        prefix = f'Jog:Start T1 F{int(frame == "tool")} {axis}'
    speed = number(velocity, 120 if joint or axis in 'ABC' else 300)
    if not float(speed):
        raise ValueError('Jog velocity must be nonzero')
    return prefix + speed


def run(robot, command, duration, cancel, hold):
    """Called under the session lock. Only an acknowledged USER stop succeeds."""
    if cancel is not None and cancel.is_set():
        raise MotionError('Cancelled before Jog')
    if hold is not None and not hold._active(claim=True):
        raise MotionError('Jog requires a fresh operator hold')
    start = last = time.monotonic()
    started = stopping = terminal = requested = False
    stop_at = None

    def tick():
        nonlocal last, stop_at, requested
        now = time.monotonic()
        if stop_at is not None:
            if now - stop_at > 5:
                raise ReplyTimeout('Jog stop unconfirmed')
            return
        if now - last >= .25:
            raise MotionError('Jog communication delay, stop unconfirmed')
        if (now - start >= duration or (cancel is not None and cancel.is_set())
                or (hold is not None and not hold._active())):
            stop_at = now
            requested = True
            robot._write('Jog:Stop')
        elif started and now - last >= .1:
            robot._write('Jog:Heartbeat')
            last = now

    try:
        for line in robot._lines(command, timeout=duration + 6, tick=tick):
            if line == 'Jog:Started' and not started:
                started = True
            elif line.startswith('Jog:Rejected'):
                terminal = not started
                raise MotionError(line)
            elif line == 'Jog:Stopping' and started:
                stopping = True
                if stop_at is None:
                    stop_at = time.monotonic()
            elif line.startswith('Jog:Stopped '):
                terminal = True
                if started and stopping and requested and line == 'Jog:Stopped USER':
                    return
                raise MotionError(line)
            elif re.fullmatch(r'(TI|I|A)\d+ V\d+', line):
                continue
            elif not started or line not in ('Jog:Info NORMAL', 'Jog:Info WRIST_ASSIST',
                                              'Jog:Info SPEED_REDUCED'):
                raise MotionError('Unexpected Jog reply: ' + line)
    finally:
        if not terminal and stop_at is None:
            # Start may have reached the controller even if its reply was lost.
            try:
                robot._write('Jog:Stop')
            except Exception:
                pass  # Preserve the original exception. Standstill is unknown.
