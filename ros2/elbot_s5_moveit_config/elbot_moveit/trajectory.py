"""Check ROS trajectory fields against the simulation model before use."""
import math
import xml.etree.ElementTree as ET

from .kinematics import JOINTS

VELOCITY = .5
ACCELERATION = 1.


def validate(path, description, first, goal):
    names = list(path.joint_names)
    if sorted(names) != list(JOINTS) or len(path.points) < 2:
        raise ValueError('Expected a six-axis path with at least two samples')
    order = [names.index(j) for j in JOINTS]
    robot = ET.fromstring(description)
    limits = [robot.find(f"joint[@name='{j}']/limit").attrib for j in JOINTS]
    times, samples = [], []
    for pt in path.points:
        stamp = pt.time_from_start
        if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
            raise ValueError('Invalid time')
        ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if times and ns <= times[-1]:
            raise ValueError('Times must increase strictly')
        if len(pt.positions) != 6 or not all(map(math.isfinite, pt.positions)):
            raise ValueError('Invalid position vector')
        q = [pt.positions[i] for i in order]
        for j, value in enumerate(q):
            if not float(limits[j]['lower']) <= value <= float(limits[j]['upper']):
                raise ValueError('Joint outside CAD bounds')
        for values, cap in [(pt.velocities, VELOCITY), (pt.accelerations, ACCELERATION)]:
            if len(values) not in (0, 6) or not all(math.isfinite(x) and abs(x) <= cap + 1e-6
                                                    for x in values):
                raise ValueError('Invalid velocity or acceleration')
        if len(pt.effort):
            raise ValueError('Unexpected effort trajectory')
        if times:
            dt = (ns-times[-1]) * 1e-9
            if any(abs(x-y) > (VELOCITY+1.e-6)*dt for x,y in zip(q, samples[-1])):
                raise ValueError('Segment exceeds nominal speed')
        times.append(ns)
        samples.append(q)
    for actual, expected in [(samples[0], first), (samples[-1], goal)]:
        if len(expected) != 6 or any(not math.isclose(a,b,abs_tol=.001)
                                     for a,b in zip(actual, expected)):
            raise ValueError('Unexpected trajectory endpoint')
    return samples
