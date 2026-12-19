#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
run=${1:?Usage: bash gazebo/check_clearance.sh RUN_DIR WORLD}
world=${2:?Specify the recorded world name}
case "$world" in
  multilevel_inspection|partitioned_inspection) ;;
  *) echo 'Choose multilevel_inspection or partitioned_inspection.' >&2; exit 1 ;;
esac
check="$run/clearance-final/omit-diagonals"
options=()
mode=${3:-}
case "$mode" in
  ''|handoff|handoff-view) ;;
  *) echo 'Choose handoff or handoff-view for a startup comparison.' >&2; exit 1 ;;
esac
if [[ -n "$mode" ]]; then
  handoff=$(sed -n 's/^Startup handoff simulation time: \([0-9][0-9]*\) ms$/\1/p' "$run/route.log")
  if [[ ! "$handoff" =~ ^[0-9]+$ ]]; then
    echo 'Expected one simulation timestamp in route.log.' >&2
    exit 1
  fi
  check="$run/$mode"
  options=(--handoff-ms "$handoff")
  if [[ "$mode" == handoff-view ]]; then options+=(--look-ahead); fi
fi

python3 -m drone_inspection.replay "$run/poses.jsonl" "$run/scans.jsonl" \
  --require-multielevation --filter-self-returns --omit-diagonal-channels --output "$check/beams.csv"
python3 -m drone_inspection.conflict_trial "$check/beams.csv" "$run/poses.jsonl" \
  --world "gazebo/worlds/$world.sdf" --grid-faces --output "$check" "${options[@]}"
