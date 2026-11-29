#!/usr/bin/env bash
set -eo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
root=$(cd "$here/../.." && pwd)
mkdir -p "$root/.local"
out=$(mktemp -d "$root/.local/gazebo-probe.XXXXXX")
source /opt/ros/humble/setup.bash
measure_args=()
camera_pids=()
scene="$here/dual_camera.sdf"
bridge_topics=(
  '/backend_probe/forward@sensor_msgs/msg/Image[gz.msgs.Image'
  '/backend_probe/downward@sensor_msgs/msg/Image[gz.msgs.Image'
)
flow=false
if [[ ${1:-} == --moving || ${1:-} == --flow ]]; then
  fixture_args=()
  if [[ $1 == --flow ]]; then
    flow=true
    fixture_args+=(--flow-fixture)
  fi
  shift
  if $flow && [[ $# != 1 ]]; then
    printf 'Usage: %s --flow <isolated production install>\n' "$0" >&2
    exit 2
  fi
  scene="$out/moving-camera.sdf"
  python3 -B "$here/build_moving_camera.py" "$scene" "${fixture_args[@]}"
  measure_args+=(--expect-motion)
  bridge_topics+=('/backend_probe/moving_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry')
fi
if [[ $# -gt 0 ]]; then
  [[ $# == 1 ]]
  # Explicitly pass only an isolated build, never the protected workspace.
  overlay=$(realpath "$1")
  [[ "$overlay/" == "$root/.local/"* && -r "$overlay/local_setup.bash" ]]
  source "$overlay/local_setup.bash"
  measure_args+=(--production-ingress)
fi
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=174 ROS_LOG_DIR="$out"
export GZ_PARTITION="mongla-backend-$$" GZ_IP=127.0.0.1
export GZ_SIM_RESOURCE_PATH="$here"
export GZ_FUEL_CACHE_PATH="$out/fuel"
unset DISPLAY
wait_clean() {
  local pid=$1 status=0
  wait "$pid" || status=$?
  if (( status != 0 && status != 130 )); then
    printf 'Process %d teardown exit %d; see %s\n' "$pid" "$status" "$out" >&2
    return 1
  fi
}
cleanup() {
  local pid failed=0
  if [[ -n ${sim:-} ]]; then
    # Stop the producer before destroying the bridge's transport subscriptions.
    kill -INT -- "-$sim" 2>/dev/null || true
    wait_clean "$sim" || failed=1
  fi
  for pid in "${camera_pids[@]}" ${bridge:+"$bridge"}; do
    kill -INT "$pid" 2>/dev/null || true
  done
  for pid in "${camera_pids[@]}" ${bridge:+"$bridge"}; do
    wait_clean "$pid" || failed=1
  done
  return "$failed"
}
trap 'cleanup || true' EXIT
printf 'Artifacts: %s\n' "$out"
setsid gz sim -r -s --headless-rendering -v 3 "$scene" >"$out/gazebo.txt" 2>&1 & sim=$!
/opt/ros/humble/lib/ros_gz_bridge/parameter_bridge "${bridge_topics[@]}" >"$out/bridge.txt" 2>&1 & bridge=$!
if [[ ${#measure_args[@]} -gt 0 ]]; then
  camera="$overlay/mongla_vision/lib/mongla_vision/camera_node"
  for direction in forward downward; do
    "$camera" --ros-args -r "__node:=camera_$direction" \
      -p source:=ros_topic -p "name:=$direction" -p "topic:=/backend_probe/$direction" \
      -p width:=1280 -p height:=720 >"$out/ingress-$direction.txt" 2>&1 & camera_pids+=("$!")
  done
fi
if $flow; then
  "$(ros2 pkg prefix mongla_vision)/lib/mongla_vision/flow_node" --ros-args \
    -p medium:=air -p pool_depth_m:=2.01 -p "calibration:=$out/pinhole-calibration.json" \
    -p caustic_suppression:=false -p estimate_time_offset:=false -p time_offset_s:=0.0 \
    >"$out/flow.txt" 2>&1 & camera_pids+=("$!")
  python3 -B "$here/probe_flow.py" "$out"
else
  python3 "$here/measure.py" "$out" "${measure_args[@]}"
fi
trap - EXIT
cleanup
