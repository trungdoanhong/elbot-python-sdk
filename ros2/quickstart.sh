#!/usr/bin/env bash
# Build only the two public ROS packages in a disposable, offline container.
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
root=$(dirname "$here")
case "${1:-}" in
  ''|--shell) ;;
  *) echo 'Usage: bash ros2/quickstart.sh [--shell]' >&2; exit 2 ;;
esac
if [[ ! -f "$root/elbot/__init__.py" || ! -f "$here/elbot_driver/package.xml" ]]; then
  echo 'Use the full elbot-python-sdk repository. The ROS-only ZIP omits the SDK.' >&2
  exit 1
fi
command -v docker >/dev/null || { echo 'Docker with Linux containers is required.' >&2; exit 1; }
docker info >/dev/null 2>&1 || { echo 'Start your Docker engine and retry.' >&2; exit 1; }
image=ros:jazzy-ros-base
id=$(docker image inspect --format '{{.Id}}' "$image" 2>/dev/null) || {
  echo "Missing image. First run: docker pull $image" >&2
  exit 1
}
tty_args=()
if [[ ${1:-} == --shell ]]; then tty_args=(-it); fi
exec docker run --pull=never --network=none --rm --init --cap-drop=ALL \
  --security-opt=no-new-privileges "${tty_args[@]}" \
  -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e ROS_DOMAIN_ID=72 \
  -e HOME=/tmp/home \
  -v "$root/elbot:/sdk/elbot:ro" \
  -v "$here/elbot_interfaces:/ws/src/elbot_interfaces:ro" \
  -v "$here/elbot_driver:/ws/src/elbot_driver:ro" \
  -v "$here/quick_check.py:/ws/quick_check.py:ro" \
  --entrypoint bash "$id" -ec '
    mkdir -p "$HOME"
    cd /ws
    source /opt/ros/jazzy/setup.bash
    export PYTHONPATH="/sdk:$PYTHONPATH"
    colcon build --base-paths src
    source install/setup.bash
    export PYTHONDONTWRITEBYTECODE=1
    ros2 launch elbot_driver sim.launch.py > /tmp/elbot-sim.log 2>&1 &
    sim=$!
    cleanup() {
        status=$?
        if [ "$status" != 0 ]; then cat /tmp/elbot-sim.log >&2; fi
        kill -TERM "$sim" 2>/dev/null || true
        wait "$sim" || true
    }
    trap cleanup EXIT
    timeout 40 python3 -u quick_check.py
    if [[ $1 == --shell ]]; then
        echo "Try ros2 topic list or ros2 topic echo --once /elbot_sim/joint_states"
        echo "Type exit to stop the simulation."
        bash --noprofile --norc -i
    fi
  ' elbot-quickstart "${1:-}"
