#!/usr/bin/env bash
# Run from a sourced ROS 2 Jazzy environment, with motioncheck installed.
set -eo pipefail
cd "$(dirname "$0")/.."
for tool in ros2 gz motioncheck timeout setsid; do
  command -v "$tool" >/dev/null || { echo "Missing: $tool" >&2; exit 2; }
done
if (( $# == 0 )); then
  out=$(mktemp -d -p "${TMPDIR:-/tmp}" motion-bench.XXXXXXXX)
elif (( $# == 1 )); then
  out=$1
  mkdir -- "$out"
else
  echo "Usage: bash sim/run.sh [new-output-directory]" >&2
  exit 2
fi
echo "Reports: $out"
export GZ_PARTITION="motion_$$" ROS_DOMAIN_ID=$((20 + $$ % 70))
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
pids=()
cleanup() {
  for id in "${pids[@]}"; do kill -TERM -- "-$id" 2>/dev/null || true; done
  if [[ ! -f "$out/arc.csv" ]]; then tail -n 60 "$out"/*.log || true; fi
}
trap cleanup EXIT
setsid gz sim -r -s -v 3 "$PWD/sim/bench.sdf" >"$out/gazebo.log" 2>&1 &
pids+=("$!")
setsid ros2 run ros_gz_bridge parameter_bridge \
  '/bench/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist' \
  '/bench/wheels@nav_msgs/msg/Odometry[gz.msgs.Odometry' \
  '/bench/truth@nav_msgs/msg/Odometry[gz.msgs.Odometry' >"$out/bridge.log" 2>&1 &
pids+=("$!")
timeout 150s python3 sim/record.py "$out"
status=0
for case in straight reverse spin arc; do
  motioncheck check "$case" "$out/$case.csv" | tee "$out/$case.json" || status=1
done
exit "$status"
