#!/usr/bin/env bash
set -eo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
root=$(cd "$here/../.." && pwd)
mkdir -p "$root/.local"
[[ $# == 1 ]]
stack=$(realpath "$1")
[[ "$stack/" == "$root/.local/"* && -r "$stack/ros/install/local_setup.bash" ]]
out=$(mktemp -d "$root/.local/stonefish-probe.XXXXXX")
source /opt/ros/humble/setup.bash
source "$stack/ros/install/local_setup.bash"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=175 ROS_LOG_DIR="$out"
export LD_LIBRARY_PATH="$stack/install/lib:${LD_LIBRARY_PATH:-}"
ulimit -c 0
printf 'Artifacts: %s\n' "$out"
"$stack/ros/install/stonefish_ros2/lib/stonefish_ros2/stonefish_simulator" \
  "$stack/install/share/Stonefish" "$here/dual_camera.scn" 500 960 540 low \
  >"$out/stonefish.txt" 2>&1 & sim=$!
cleanup() {
  kill -TERM "$sim" 2>/dev/null || true
  wait "$sim" || printf 'Stonefish exit: %s (see %s/stonefish.txt)\n' "$?" "$out" >&2
}
trap cleanup EXIT
python3 "$here/measure.py" "$out" --stonefish
