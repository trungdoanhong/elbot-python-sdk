#!/usr/bin/env bash
# Only an existing, trusted image with the required ROS packages. No pull, installation or devices.
set -euo pipefail
: "${ELBOT_DESCRIPTION:?Set ELBOT_DESCRIPTION to the elbot_s5_description directory}"
: "${ELBOT_SIM_IMAGE:?Set ELBOT_SIM_IMAGE to the local Jazzy image with MoveIt and controllers}"
pkg=$(cd "$(dirname "$0")/.." && pwd)
model=$(cd "$ELBOT_DESCRIPTION" && pwd)
test -r "$model/urdf/elbot_s5.urdf"
id=$(docker image inspect --format '{{.Id}}' "$ELBOT_SIM_IMAGE")
docker run --pull=never --network=none --rm --init --cap-drop=ALL \
  --security-opt=no-new-privileges -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  -e ROS_DOMAIN_ID=86 -e PYTHONDONTWRITEBYTECODE=1 -e HOME=/tmp/elbot-home \
  -v "$pkg:/sim/src/elbot_s5_moveit_config:ro" -v "$model:/sim/src/elbot_s5_description:ro" \
  --entrypoint bash "$id" -ec '
    mkdir -p "$HOME"
    source /opt/ros/jazzy/setup.bash
    cd /sim
    colcon build --base-paths src --packages-select elbot_s5_description elbot_s5_moveit_config
    source install/setup.bash
    cd src/elbot_s5_moveit_config
    for arg in "$@"; do
      if [[ $arg == --rviz ]]; then
        export DISPLAY=:90 LIBGL_ALWAYS_SOFTWARE=1 QT_X11_NO_MITSHM=1 LP_NUM_THREADS=2
        export XDG_RUNTIME_DIR=/tmp/elbot-runtime
        mkdir -m 700 "$XDG_RUNTIME_DIR"
        Xvfb :90 -screen 0 1440x960x24 -nolisten tcp &
        break
      fi
    done
    exec python3 -B -u test/integration.py "$@"
  ' elbot-integration "$@"
