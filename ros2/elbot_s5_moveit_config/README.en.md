# ELBOT S-5 simulation with MoveIt 2 and ros2_control

[Tiếng Việt](README.md)

**ELBOT ROS 2 0.2.0 has been tested in simulation only. It has not been tested on a physical robot.**

Use this preview to plan and replay six-axis motion in ROS 2 Jazzy on Ubuntu 24.04. MoveIt uses OMPL RRTConnect. The joint trajectory controller drives a position-only `mock_components/GenericSystem`. The Python API can also run offline.

This package is for simulation only. Keep it in an isolated environment with no devices, external network, controller bridge or other joint state publishers. The CAD zero pose is a reference pose. It does not identify the physical robot’s home position.

## Run the three scenarios

You need Docker, this source folder and a separately supplied copy of [`elbot_s5_description`](https://elbot.vn/en/buy/urdf/) 1.0.0 containing `urdf/elbot_s5.urdf` and its meshes. The model is not bundled with the SDK. Run the commands from the directory containing this file.

Set `ELBOT_SIM_IMAGE` to an existing local Jazzy image with the dependencies listed in [test/Dockerfile](test/Dockerfile). To build one, the following command downloads the base image and ROS and Ubuntu packages as needed. Only the Dockerfile is passed to the builder.

```bash
export ELBOT_SIM_IMAGE=elbot-jazzy-sim:local
docker build -t "$ELBOT_SIM_IMAGE" - < test/Dockerfile
```

Replace the model path below. The runner uses the local image ID, mounts both packages read-only, disables external networking and removes the test container when it exits.

```bash
export ELBOT_DESCRIPTION=/absolute/path/to/elbot_s5_description
bash test/docker.sh
bash test/docker.sh --rviz
```

The second run starts RViz on an Xvfb virtual display. It waits for MotionPlanning to connect to the arm group. No window appears on the host. Use `--case demo`, `--case detour` or `--case pick-place` to repeat a single scenario.

| Expected output | What the test verifies |
| --- | --- |
| `Passed demo` | All six joints move from `cad_zero` to `demo`. Intermediate feedback is present and final error stays below 0.002 rad per joint. |
| `Passed detour` | A 45 mm radius sphere blocks the direct sweep at J1 = 0.45 rad. OMPL finds a route to J1 = 0.90 rad. The test checks planned samples and reported positions against the scene. |
| `Passed pick-place` | The arm attaches, lifts, transfers, releases and retracts. The box centre read back from MoveIt must be within 2 mm of the target after retraction. |

Each test starts a fresh simulation. OMPL uses random sampling, so point counts, paths and times vary. A nonzero exit code means the run failed. Inspect the first error above the Python traceback.

The S-5 configuration sets the RRTConnect extension range to 0.25 in joint space and limits path rounding during time parameterization to 0.002 rad. MoveIt validates the timed result. Invalid paths are rejected before dispatch.

## Try the offline Python API

Use Python 3.9 or later with NumPy and the same model path. The offline planner tries a direct joint-space path with quintic timing, then a bounded set of detours. It checks CAD meshes, static boxes and the attached payload at discrete points. A search failure may mean the solver exhausted its candidates. The offline clock advances without waiting in real time.

```bash
PYTHONPATH=. python3 -B examples/pick_place.py
PYTHONPATH=. python3 -B examples/detour.py
PYTHONPATH=. python3 -B -W error test/test_client.py -v
```

In the following example, the target is the **centre of the box**. Positions and dimensions use metres in `base_link`. Joint coordinates are radians ordered J1 through J6. Quaternions use XYZW order.

```python
from elbot_moveit import Elbot

with Elbot() as arm:
    (x, y, z), orientation = arm.pose
    arm.add_box("part", (x, y, z - .022), (.035, .035, .040))
    arm.pick("part")
    arm.move_to(x, y, z + .045)
    arm.move_to(x + .025, y - .060, z + .045)
    arm.place((x + .025, y - .060, z - .022))
    arm.move_to(x + .025, y - .060, z + .045)
    print(arm.box_pose("part"))
```

| Method | Behaviour |
| --- | --- |
| `plan_joints(q)` | Returns positions, times, duration and planner. Use `detour=False` for a direct offline attempt. |
| `execute(plan)` | Accepts only the latest plan, once, in the same session. Scene changes invalidate it. |
| `move_joints(q)` | Plans and executes a joint goal. |
| `move_to(x, y, z, xyzw=None)` | Solves for a tool pose. Keeps the current orientation by default. Intermediate tool motion can curve. |
| `add_box(name, position, size)`, `remove_box(name)` | Add or remove an axis-aligned box using full dimensions. |
| `close_gripper(name)`, `open_gripper()` | Attach within 5 mm of the top centre, or release in place. Read `holding` to identify the payload. |
| `pick(name)`, `place(position)` | Approach and attach, or move and release. Specify lift, transfer and retraction waypoints separately. |

Malformed values raise `ValueError`, unknown objects raise `KeyError`, and planning failures raise `PlanningError`. Restart the simulation after a failed ROS scene update or failed execution. The MoveIt backend does not fall back to the offline solver.

## Use an existing ROS workspace

Use a dedicated Linux container with only the loopback interface, no static peers and no other ROS nodes. Put both packages in `src/` and build from the workspace root.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --packages-select elbot_s5_description elbot_s5_moveit_config
```

In each terminal, begin in the workspace root.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=86
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
cd src/elbot_s5_moveit_config
```

In the first terminal, run `ros2 launch elbot_s5_moveit_config mock.launch.py`. Add `rviz:=true` for an existing display. Select group `arm` and fixed frame `base_link`. Enable **MotionPlanning → Planning Request → Query Goal State** to manipulate a target. The goal overlay starts hidden so the model colours remain visible.

In the second terminal, run one of the following commands from a fresh launch.

```bash
python3 -B test/verify_moveit.py --obstacle
python3 -B test/verify_moveit.py --obstacle --execute-mock
python3 -B examples/pick_place.py --backend moveit
```

The first command plans only. The second executes the detour through the simulated controller. The third uses `Elbot(backend="moveit")` with the real MoveIt services and a virtual workpiece. The standalone `test/ros_client_fixture.py` creates substitute services for protocol checks. Run it only in an empty graph, separately from the launch.

## Limitations and diagnostics

- The system models a rigid attachment. There are no physical gripper fingers, gravity, slip, payload dynamics, braking, wiring or real controller timing. The last two wrist links may touch the payload. Discrete checks do not guarantee clearance between samples.
- The 0.5 rad/s velocity and 1 rad/s² acceleration limits are simulation settings. Docker may deny FIFO scheduling or miss the target 100 Hz rate. Simulation errors do not predict hardware accuracy.
- No depth sensor or object recognition server is configured. OctoMap and `/recognize_objects` diagnostics are expected with explicit scene objects. This simulation cannot detect real people or obstacles.
- On Jazzy ARM64 with MoveIt 2.12.4 the launch keeps the simple controller manager library loaded for the lifetime of `move_group` to avoid a callback teardown crash. The setting is local to that process. The statistics publisher may report a closed ROS context at shutdown. Verify process exit and the final test result.
