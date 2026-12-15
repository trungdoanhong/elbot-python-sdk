# ELBOT Python SDK

[![Tests](https://github.com/trungdoanhong/elbot-python-sdk/actions/workflows/release.yml/badge.svg?branch=main)](https://github.com/trungdoanhong/elbot-python-sdk/actions/workflows/release.yml)
[English guide](https://elbot.vn/en/python-sdk/) · [Hướng dẫn tiếng Việt](https://elbot.vn/vi/python-sdk/) · [G-code reference](https://elbot.vn/en/gcode/)

Use Python to read an ELBOT six-axis controller over USB, inspect drive and input status, and try linear and joint commands offline.

**Preview 0.1.0** targets ELBOT firmware 1.00, build ba34c9f. Tested with a protocol simulator and virtual serial ports. Physical hardware validation is pending.

## Install

Use Python 3.9+ in a fresh virtual environment. Install from [PyPI](https://pypi.org/project/elbot-robotics/):

```sh
python -m pip install elbot-robotics
```

To install from this checkout, run `python -m pip install .` in the repository root. You can also install the [wheel from ELBOT](https://elbot.vn/en/python-sdk/#install). The distribution name is `elbot-robotics`. Import it as `elbot`.

## Try it without hardware

```python
from elbot import Robot

with Robot.simulated() as robot:
    print(robot.get_state())
    print(robot.read_input(0))
    x, y, z = robot.get_position()[:3]
    result = robot.move_linear((x + 5, y, z), speed=10, acceleration=50, jerk=500)
    print(result.pose[:3])  # (455.0, 120.0, 300.0)
```

The simulator stores pose and joints independently. It does not model kinematics, reach, collisions or timing.

## Inspect a USB device

Run `python examples/02_usb.py` to list ports, then specify the verified port, for example `python examples/02_usb.py --port COM4`. The USB client is read-only by default. Use a single writer, automatic reports off and the default Ok acknowledgement.

Read the [hardware checklist](https://elbot.vn/en/python-sdk/#hardware) before enabling motion. Verify the installed build separately from the version string. Never copy simulation targets to a physical robot. A timeout or closed port does not confirm standstill. The SDK never automatically resets a fault or retries a move.

## Examples and tests

[Six scripts](https://github.com/trungdoanhong/elbot-python-sdk/tree/main/examples) cover simulation, USB, inputs, linear motion, joint motion and rejected targets.

```sh
python -m unittest discover -s tests -v
```

The serial integration tests use POSIX pseudo-terminals and skip on Windows. No physical port is required.
