"""Conversions and validation shared by the ROS callbacks."""
from math import cos, degrees, isfinite, radians, sin

NAMES = [f'joint_{i}' for i in range(1, 7)]


def quaternion(w, u, v):
    """Firmware OrientationMath.h, returned as ROS x, y, z, w."""
    angles = [radians(x) / 2 for x in (w, u, v)]
    cx, cy, cz = map(cos, angles)
    sx, sy, sz = map(sin, angles)
    return (cz*cy*sx - sz*sy*cx, cz*sy*cx + sz*cy*sx,
            sz*cy*cx - cz*sy*sx, cz*cy*cx + sz*sy*sx)


def motion(kind, target, speed, acceleration, jerk):
    if kind not in (0, 1) or len(target) != (6 if kind == 0 else 3):
        raise ValueError('Provide J1..J6 in radians or XYZ in metres')
    convert = degrees if kind == 0 else lambda value: value * 1000
    position = tuple(map(convert, target))
    profile = tuple(map(convert, (speed, acceleration, jerk)))
    if not all(isfinite(x) and abs(x) <= 10000 for x in position):
        raise ValueError('Invalid endpoint')
    if not all(isfinite(x) and 0 < round(x, 4) and x <= limit
               for x, limit in zip(profile, (4000, 60000, 6000000))):
        raise ValueError('Invalid profile')
    return position, dict(zip(('speed', 'acceleration', 'jerk'), profile))


def fresh(now_ns, stamp):
    then = stamp.sec * 1_000_000_000 + stamp.nanosec
    return then > 0 and 0 <= stamp.nanosec < 1_000_000_000 and 0 <= now_ns - then <= 500_000_000


def write(robot, request):
    if request.mode == 0 and request.value in (0, 1):
        return robot.write_output(request.index, bool(request.value), tool=request.tool)
    if request.mode in (1, 2) and not request.tool:
        return robot.write_analog(request.index, request.value, bits=8 if request.mode == 1 else 16)
    raise ValueError('Invalid output mode, tool or value')
