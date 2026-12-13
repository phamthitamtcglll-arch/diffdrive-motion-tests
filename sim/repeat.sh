#!/usr/bin/env bash
# A fresh Gazebo server and bridge per trial. Keep failed runs for diagnosis.
set -eo pipefail
cd "$(dirname "$0")/.."
if (( $# != 2 )) || [[ ! $1 =~ ^([2-9]|[1-9][0-9]|100)$ ]]; then
  echo "Usage: bash sim/repeat.sh COUNT(2..100) NEW_DIRECTORY" >&2
  exit 2
fi
mkdir -- "$2"
dirs=()
status=0
for ((i=1; i<=$1; i++)); do
  path="$2/trial-$i"
  dirs+=("$path")
  echo "Trial $i / $1"
  bash sim/run.sh "$path" || status=1
done
motioncheck summarize "${dirs[@]}" | tee "$2/summary.json"
exit "$status"
