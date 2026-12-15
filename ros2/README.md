# ELBOT ROS 2 · 0.2.0 preview

**Tested in simulation only. This release has not been validated on a physical ELBOT robot.**

**Bản này mới được kiểm thử trong mô phỏng, chưa được thử trên robot ELBOT thật.**

[Tiếng Việt](https://elbot.vn/vi/python-sdk/#ros2) · [English](https://elbot.vn/en/python-sdk/#ros2) · [Download ROS 2 workspace](https://elbot.vn/downloads/elbot-ros2-0.2.0.zip)

[Hướng dẫn chạy lần đầu bằng tiếng Việt](README.vi.md)

## Choose a simulator

| Goal | Package | Requirements |
| --- | --- | --- |
| Test topics, I/O and single motion goals | `elbot_driver` and `elbot_interfaces` | ROS 2 Jazzy, Python SDK 0.2.0. No model or display required. |
| Plan collision-free paths and run a virtual pick and place | [elbot_s5_moveit_config](elbot_s5_moveit_config/README.en.md) | MoveIt 2, ros2_control and the separately supplied [S-5 URDF package](https://elbot.vn/en/buy/urdf/). RViz2 is optional. |

**New in this workspace** · [MoveIt setup and examples](elbot_s5_moveit_config/README.en.md) · [Hướng dẫn MoveIt bằng tiếng Việt](elbot_s5_moveit_config/README.md)

The MoveIt example uses a mock controller and a virtual attachment. There is no trajectory bridge to the hardware driver. Run the two simulators separately. The workspace tag is `ros2-0.2.0`. The existing driver and interface packages retain their 0.1.0 versions.

## First run with Docker

Use a terminal with Bash, Git and a running Docker engine for Linux containers. On Windows use a WSL2 terminal with Docker integration. Start in a directory where `elbot-python-sdk` does not already exist. If you have a current checkout, start in its root and skip the first two lines.

```bash
git clone --depth 1 https://github.com/trungdoanhong/elbot-python-sdk.git
cd elbot-python-sdk
docker pull ros:jazzy-ros-base
bash ros2/quickstart.sh
```

The first download needs internet access. Skip the pull if you already have the image. The helper uses the SDK source from the repository and builds two ROS packages in a new container. It mounts the source read-only and disables external networking. You do not need a physical robot, a model, ROS or pip on the host. This is a terminal demo. No 3D window opens.

Expected output after the build

```text
ELBOT-SIM | 6 joints | simulation only
Simulated J6 = 47.00 deg
A0 = 2048 | D3 = 1 -> 0
X = 0.455 m | verified
PASS ELBOT ROS 2 basic simulation
```

The container exits automatically. For an interactive session, run the following command from the same repository root.

```bash
bash ros2/quickstart.sh --shell
```

Wait for the `bash` prompt after the check. Run these commands **inside that prompt**. The sixth position is approximately 0.8203 rad (47°). D3 is the fourth element in the output array. Send a new X goal and check the pose. The basic simulator stores joint angles and XYZ independently.

```bash
ros2 topic echo --once /elbot_sim/joint_states
ros2 service call /elbot_sim/elbot/get_outputs elbot_interfaces/srv/GetOutputs "{}"
ros2 action send_goal /elbot_sim/elbot/move elbot_interfaces/action/Move "{kind: 1, target: [0.460, 0.12, 0.30], speed: 0.01, acceleration: 0.05, jerk: 0.5}"
ros2 topic echo --once /elbot_sim/elbot/pose
exit
```

Look for `SUCCEEDED`, `verified: true` and `x: 0.46`. Use `exit` to close the session. A new run builds a clean workspace. To see the Python client, read [quick_check.py](quick_check.py). For a 3D simulation, see the [MoveIt guide](elbot_s5_moveit_config/README.en.md). It requires a separately supplied model.

### If the first run fails

| Symptom | What to check |
| --- | --- |
| Missing script or SDK | Use the full GitHub repository on the main branch. The older ROS-only 0.2.0 ZIP and tag predate this helper. |
| Cannot contact Docker | Start Docker and check that `docker info` succeeds in the same terminal. |
| Image missing | Run `docker pull ros:jazzy-ros-base` once before starting the offline container. |
| No topics in a second terminal | Use the prompt provided by `--shell`. The container is isolated from host ROS nodes. |
| Missing pip or unzip in the base image | Run the helper from the host repository. It needs neither tool in the container. |

## Native Ubuntu setup for the basic simulator

Use a fresh Bash session on Ubuntu 24.04 with ROS 2 Jazzy, colcon, pip and initialized, updated rosdep. Start in the ros2 directory of this repository or the extracted root of the ROS-only ZIP. Use a fresh workspace. The Python dependency directory stays outside the system Python installation.

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/elbot_ws/src
cp -R elbot_interfaces elbot_driver ~/elbot_ws/src/
cd ~/elbot_ws
rosdep install --from-paths src --ignore-src -y
python3 -m pip install --target "$HOME/elbot_ws/deps" elbot-robotics==0.2.0
export PYTHONPATH="$HOME/elbot_ws/deps:$PYTHONPATH"
colcon build --base-paths src
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch elbot_driver sim.launch.py
```

Keep the first terminal open and wait for ELBOT-SIM. In another terminal on the same host, load the workspace and run the demo. The demo reads the simulated joints and sends an absolute J6 target of 47°. Hardware rejects its empty timestamp.

```bash
source /opt/ros/jazzy/setup.bash
source ~/elbot_ws/install/setup.bash
export PYTHONPATH="$HOME/elbot_ws/deps:$PYTHONPATH"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 run elbot_driver demo
ros2 topic echo --once /elbot_sim/joint_states
ros2 topic echo --once /elbot_sim/elbot/pose
ros2 service call /elbot_sim/elbot/set_output elbot_interfaces/srv/SetOutput "{index: 3, value: 1}"
ros2 service call /elbot_sim/elbot/get_outputs elbot_interfaces/srv/GetOutputs "{}"
ros2 service call /elbot_sim/elbot/set_output elbot_interfaces/srv/SetOutput "{index: 3, value: 0}"
ros2 action send_goal /elbot_sim/elbot/move elbot_interfaces/action/Move "{kind: 1, target: [0.455, 0.12, 0.30], speed: 0.01, acceleration: 0.05, jerk: 0.5}"
```

Stop the launch with Ctrl+C. If the driver reports `No module named elbot`, confirm `python3 -c "import elbot"` works after exporting PYTHONPATH. If `elbot_driver` cannot be found, source the workspace in both terminals.

## Graph

All names are relative. The demo launch adds the /elbot_sim namespace. Standalone driver defaults to the root namespace, simulated transport and read-only permissions.

| Name | ROS type | Contract |
| --- | --- | --- |
| joint_states | sensor_msgs/msg/JointState | joint_1 through joint_6 in radians, controller convention |
| elbot/pose | geometry_msgs/msg/PoseStamped | metres, XYZW quaternion, configurable frame_id (elbot_base) |
| diagnostics | diagnostic_msgs/msg/DiagnosticArray | model, firmware, permissions, transport and M463 drive issues |
| elbot/read_input | elbot_interfaces/srv/ReadInput | digital board 0–9 or tool 0–1, analog board 0–1. USB or simulator only |
| elbot/get_outputs | elbot_interfaces/srv/GetOutputs | modes and raw values in channel order, board or tool |
| elbot/set_output | elbot_interfaces/srv/SetOutput | mode 0 digital (0/1), 1 analog (0–255), 2 analog (0–65535). Digital board 0–7 or tool 0–1. Analog board 0–1 |
| elbot/move | elbot_interfaces/action/Move | kind 0 absolute J1–J6 in radians, kind 1 absolute XYZ in metres at fixed orientation. Positive speed, acceleration and jerk in corresponding SI units |

A state sample shares one timestamp. The driver polls while idle at rate_hz (default 5.0, range 0.5–20.0). Polling pauses during blocking SDK operations. Concurrent moves are rejected. Check success on services and both action status and verified on motion. The endpoint is checked by the SDK. The 30 s motion reply timeout and cancellation cannot guarantee standstill. Cancel requests use the SDK Motion:Stop exchange for an active move. A communication or motion error closes the session. Verify the machine before restarting. No automatic retry. Output readback verifies registers only, and disconnect does not clear loads.

## Connect read-only

Close all other clients first. Choose one command with the actual address. The driver never scans devices.

```bash
ros2 run elbot_driver driver --ros-args -p transport:=usb -p device:=/dev/ttyACM0
ros2 run elbot_driver driver --ros-args -p transport:=ethernet -p host:=192.0.2.10 -p port:=23
```

Use a trusted, isolated machine and network. Local discovery alone is not access control. Check the model, firmware 1.00 build ba34c9f, frames, offsets, limits, payload, wiring, workspace, stopping distance and physical emergency stop before granting permissions. Each permission is off by default. Set expected_model to the exact controller model and explicitly enable allow_motion or allow_io at launch. Hardware Move and SetOutput require a nonzero stamp from a synchronized system clock, at most 500 ms old and never in the future. Populate it immediately before sending with a system-time ROS clock. The age check is not authentication. Never replay a request. Parameters are read-only at runtime. See the [hardware checklist](https://elbot.vn/en/python-sdk/#hardware).

## Visualization and scope

With the separately supplied elbot_s5_description package built and sourced, robot_state_publisher and RViz2 installed, keep sim.launch.py running and run `ros2 launch elbot_driver display_sim.launch.py`. Set the fixed frame to base_link. Do not start another joint state publisher. The CAD zero and directions require calibration before interpreting hardware poses. No hardware TF is inferred. The simulator keeps joint and pose registers independent, so use joint goals for RViz. The single-goal driver supports one endpoint at a time. It does not implement FollowJointTrajectory, MoveIt execution, ros2_control, network Jog or real-time streaming.

Run `colcon test --packages-select elbot_driver --return-code-on-test-failure` and `colcon test-result --verbose` in the sourced workspace. Graph tests use isolated namespaces and a localhost TCP fixture.
