from math import isclose, pi, sqrt
from types import SimpleNamespace

import pytest
from elbot_driver.core import fresh, motion, quaternion, write


def test_joint_units():
    position, profile = motion(0, [pi / 2] * 6, pi, pi, pi)
    assert position == (90,) * 6
    assert profile == dict(speed=180, acceleration=180, jerk=180)


def test_linear_units():
    position, profile = motion(1, [.4, -.3, .2], .01, .02, .1)
    assert position == (400, -300, 200)
    assert profile == dict(speed=10, acceleration=20, jerk=100)


def test_pose():
    assert quaternion(0, 0, 0) == (0, 0, 0, 1)
    actual = quaternion(180, 0, 90)
    assert all(isclose(a, b, abs_tol=1e-12)
               for a, b in zip(actual, [sqrt(.5), sqrt(.5), 0., 0.]))


@pytest.mark.parametrize('kind,target,rate', [
    (2, [0]*6, 1), (0, [0]*5, 1), (1, [0]*6, 1),
    (1, [float('nan')]*3, 1), (0, [0]*6, float('inf')),
    (0, [0]*6, 0), (1, [0]*3, 5), (1, [0]*3, 1e-10)])
def test_reject(kind, target, rate):
    with pytest.raises(ValueError):
        motion(kind, target, rate, 1, 1)


def test_command_age():
    stamp = SimpleNamespace(sec=2, nanosec=0)
    assert fresh(2_100_000_000, stamp)
    assert not fresh(1_999_999_999, stamp)
    assert not fresh(2_500_000_001, stamp)
    assert not fresh(0, SimpleNamespace(sec=0, nanosec=0))


def test_io_modes():
    for mode, value, tool in [(0, 2, False), (1, 1, True), (3, 1, False)]:
        with pytest.raises(ValueError):
            write(None, SimpleNamespace(mode=mode, value=value, tool=tool))
