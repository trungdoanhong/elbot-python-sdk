#!/usr/bin/env bash
# Uses only an existing local image. No network, device passthrough, or package installs.
set -euo pipefail
pkg=$(cd "$(dirname "$0")/.." && pwd)
: "${ELBOT_DESCRIPTION:?Set ELBOT_DESCRIPTION to the local elbot_s5_description directory}"
model=$(cd "$ELBOT_DESCRIPTION" && pwd)
test -r "$model/urdf/elbot_s5.urdf"
img=ros:jazzy-ros-base
id=$(docker image inspect --format '{{.Id}}' "$img")
echo "Local $img $id"
work=$(mktemp -d)
trap 'rm -f "$work/sweep.json"; rmdir "$work"' EXIT
python3 -B -W error "$pkg/test/geometry.py" "$work/sweep.json"
python3 -B -W error "$pkg/test/obstacle_geometry.py"
docker run --pull=never --network=none --rm --cap-drop=ALL --security-opt=no-new-privileges \
  -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e ROS_DOMAIN_ID=86 \
  -e ELBOT_DESCRIPTION=/model -e PYTHONDONTWRITEBYTECODE=1 \
  -v "$(dirname "$pkg"):/ws/src:ro" -v "$model:/model:ro" \
  -i "$id" bash -ec '
    cat >/tmp/sweep.json
    cd /tmp
    grep PRETTY_NAME /etc/os-release
    echo "ROS $ROS_DISTRO"
    colcon list --base-paths /ws/src /model
    src=/ws/src/elbot_s5_moveit_config
    cmake -S "$src" -B /tmp/mock_config > /tmp/cmake.log
    cmake --build /tmp/mock_config
    tail -3 /tmp/cmake.log
    ros2 launch "$src/launch/mock.launch.py" --show-args
    cd "$src"
    python3 test/test_config.py -v
    PYTHONPATH=. python3 -W error test/test_client.py -v
    PYTHONPATH=. python3 examples/pick_place.py
    PYTHONPATH=. python3 examples/detour.py
    python3 test/tf_probe.py /tmp/sweep.json
    python3 test/verify_moveit.py --help >/dev/null
    python3 - <<PY
from ament_index_python.packages import get_packages_with_prefixes
from pathlib import Path
import xml.etree.ElementTree as ET
for p in Path(".").rglob("*.py"):
    compile(p.read_bytes(), str(p), "exec")
index = get_packages_with_prefixes()
required = [e.text for e in ET.parse("package.xml").findall("exec_depend")]
print("Unindexed ROS packages:", ", ".join(x for x in required if x not in index and not x.startswith("python3-")))
print("Offline checks only. No MoveIt planner, ros2_control execution or RViz was started.")
PY
  ' < "$work/sweep.json"
