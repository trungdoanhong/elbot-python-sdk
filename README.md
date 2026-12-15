# ELBOT Python SDK

[![Tests](https://github.com/trungdoanhong/elbot-python-sdk/actions/workflows/release.yml/badge.svg?branch=main)](https://github.com/trungdoanhong/elbot-python-sdk/actions/workflows/release.yml)
[English guide](https://elbot.vn/en/python-sdk/) · [Hướng dẫn tiếng Việt](https://elbot.vn/vi/python-sdk/) · [G-code reference](https://elbot.vn/en/gcode/)

Use Python to read an ELBOT six-axis controller over USB or Ethernet, inspect drives, control I/O and jog a single joint or Cartesian axis. Start with the offline simulator.

**Preview 0.2.0** targets ELBOT firmware 1.00, build ba34c9f. Tested with a protocol simulator, virtual serial ports and a local TCP server. Physical hardware validation is pending.

## Install

Use Python 3.9+ in a fresh virtual environment. Install from [PyPI](https://pypi.org/project/elbot-robotics/):

```sh
python -m pip install --upgrade elbot-robotics==0.2.0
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

## Ethernet

Enable the native ASCII TCP server on an isolated, trusted LAN. Run `python examples/09_ethernet.py --host CONTROLLER_IP --port 23` with your controller address and configured port. The script only reads. Without a host it prints help. The protocol lacks authentication and encryption. Keep exactly one client connected across all interfaces because replies can be broadcast. Never expose the controller to the internet.

```python
from elbot import Robot

def inspect_controller(host, port=23):
    with Robot.ethernet(host, port) as robot:
        print(robot.model, robot.firmware, robot.get_state())
        print(robot.get_outputs())
```

Firmware 1.00 routes M7 reports to USB. Use USB for `read_input` and `read_analog`. The SDK rejects these queries on TCP before transmitting.

## I/O

```python
from elbot import Robot

with Robot.simulated() as robot:
    print(robot.write_output(3, True))              # D3
    print(robot.write_output(0, False, tool=True))  # TD0
    print(robot.write_analog(1, 32768, bits=16))    # P1
    print(robot.get_outputs()[1])                  # Output(mode='Analog16', value=32768)
    robot.write_output(3, False)
    robot.write_analog(1, 0, bits=16)
```

Board channels D0–D7 and tool channels TD0–TD1 take booleans. P0 and P1 accept raw 8-bit (0–255) or 16-bit (0–65535) counts. D0/P0 and D1/P1 share M10 report slots. A successful write returns the matching controller register. Use independent sensors for physical verification.

Both USB and Ethernet default to read-only. Writes require `allow_io=True`, an exact `expected_model` and a ready M463 report, even for zero. This permission is independent of `allow_motion`. Check wiring and loads first. Closing the session does not reset outputs. A failed write may already have taken effect. Inspect the equipment before further action.

## Jog

```python
from elbot import Robot

with Robot.simulated() as robot:
    print(robot.jog_joint(6, -2, duration=0.2).joints[5])
    print(robot.jog_cartesian("X", 5, frame="base", duration=0.2).pose)
```

Use J1–J6 as integers 1–6. Cartesian axes use frame `"base"` or `"tool"` with zero TCP offset. Signed velocity is in mm/s for XYZ (up to 300) and degrees/s for joints and ABC (up to 120). These are protocol limits. Choose validated operating limits separately. Duration is a host-side stop request after 0.05–2 seconds. Braking takes extra time. Simulation updates one scalar and omits frame transforms and dynamics.

Hardware requires `allow_motion=True`, the verified `expected_model` and a new `JogHold` per press. On press call `hold.refresh()` and run the blocking command with `hold=hold` on one worker. Refresh from the responsive UI every 50 ms only while focused and held. Call `hold.release()` on release, focus loss or exit. Never refresh from an unconditional timer. See [07_jog.py](examples/07_jog.py) for a simulated press. A 150 ms lapse expires the hold. An optional `threading.Event` passed as `cancel` can also request a stop.

The SDK renews at roughly 100 ms intervals. Firmware begins braking after more than 350 ms without a heartbeat. Success requires a USER stop, IDLE, settled state and a fresh drive check. After an exception, verify standstill locally. Do not resume automatically. Neither the SDK nor a network connection provides an emergency stop.

## ROS 2 Jazzy

**ELBOT ROS 2 0.2.0 preview has been tested in simulation only. It has not been tested on a physical robot.**

[Run your first ROS 2 simulation](ros2/README.md#first-run-with-docker) · [Chạy mô phỏng lần đầu](ros2/README.vi.md)

The [ROS 2 workspace](ros2/README.md) includes the single-goal driver and a separate S-5 simulation for MoveIt 2, ros2_control and RViz2. The basic simulator needs no CAD files. The MoveIt examples require the separately supplied S-5 model. Installing the Python SDK from PyPI does not install the ROS workspace.

[MoveIt guide in English](ros2/elbot_s5_moveit_config/README.en.md) · [Hướng dẫn tiếng Việt](ros2/elbot_s5_moveit_config/README.md)

## Examples and tests

[Nine scripts](https://github.com/trungdoanhong/elbot-python-sdk/tree/main/examples) cover simulation, USB, inputs, linear motion, joint motion rejected targets, Jog, output control and Ethernet.

```sh
python -m unittest discover -s tests -v
```

The serial integration tests use POSIX pseudo-terminals and skip on Windows. No physical port is required.
