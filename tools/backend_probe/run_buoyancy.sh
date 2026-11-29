#!/usr/bin/env bash
set -eo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
root=$(cd "$here/../.." && pwd)
mkdir -p "$root/.local"
out=$(mktemp -d "$root/.local/buoyancy-probe.XXXXXX")
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=176 ROS_LOG_DIR="$out"
export GZ_PARTITION="mongla-buoyancy-$$" GZ_IP=127.0.0.1
ulimit -c 0
printf 'Artifacts: %s\n' "$out"
setsid gz sim -s -r -v 3 "$here/buoyancy.sdf" >"$out/gz.txt" 2>&1 & sim=$!
/opt/ros/humble/lib/ros_gz_bridge/parameter_bridge \
  '/backend_probe/buoyancy_odom@nav_msgs/msg/Odometry[gz.msgs.Odometry' >"$out/bridge.txt" 2>&1 & bridge=$!
cleanup() {
  local rc=0
  kill -INT "$bridge" 2>/dev/null || true
  wait "$bridge" || rc=$?
  kill -INT -- "-$sim" 2>/dev/null || true
  wait "$sim" || true
  if (( rc != 0 && rc != 130 )); then
    printf 'Bridge teardown failed (%d); see %s/bridge.txt\n' "$rc" "$out" >&2
    return "$rc"
  fi
}
trap 'cleanup || true' EXIT
python3 "$here/probe_buoyancy.py"
trap - EXIT
cleanup
