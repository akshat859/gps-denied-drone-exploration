#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
run=${1:?Usage: bash gazebo/compare_elevations.sh RUN_DIR WORLD}
world=${2:?Specify multilevel_inspection or partitioned_inspection}
case "$world" in
  multilevel_inspection|partitioned_inspection) ;;
  *) echo 'Choose multilevel_inspection or partitioned_inspection.' >&2; exit 1 ;;
esac

python3 -m drone_inspection.replay "$run/poses.jsonl" "$run/scans.jsonl" \
  --horizontal-only --require-multielevation --output "$run/horizontal/beams.csv"
python3 -m drone_inspection.voxel_coverage "$run/horizontal/beams.csv" \
  --world "gazebo/worlds/$world.sdf" --min-sensor-height 0.8 --output "$run/horizontal"
python3 -m drone_inspection.frontier_3d "$run/horizontal/beams.csv" "$run/poses.jsonl" \
  --tracking-reserve 0.15 --output "$run/planner-horizontal"
python3 -m drone_inspection.frontier_3d "$run/beams.csv" "$run/poses.jsonl" \
  --tracking-reserve 0.15 --output "$run/planner-multi"
