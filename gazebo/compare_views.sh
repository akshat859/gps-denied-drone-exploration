#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
run=${1:?Usage: bash gazebo/compare_views.sh RUN_DIR WORLD}
world=${2:?Specify the recorded world name}
world_file="gazebo/worlds/$world.sdf"
upper="$run/upper/beams.csv"
lower="$run/lower/beams.csv"
forward="$run/lower/forward_beams.csv"

python3 -m drone_inspection.replay "$run/poses.jsonl" "$run/scans.jsonl" \
  --require-multielevation --filter-self-returns --output "$upper"
python3 -m drone_inspection.replay "$run/poses.jsonl" "$run/lower_scans.jsonl" \
  --require-multielevation --filter-self-returns --lower-view --output "$lower"
python3 -m drone_inspection.replay "$run/poses.jsonl" "$run/lower_scans.jsonl" \
  --require-multielevation --filter-self-returns --lower-view --lower-forward-sector --output "$forward"
for view in upper dual dual-forward; do
  extra=()
  if [[ "$view" == dual ]]; then extra=(--lower-beams "$lower"); fi
  if [[ "$view" == dual-forward ]]; then extra=(--lower-beams "$forward"); fi
  echo "Scoring $view view"
  python3 -m drone_inspection.voxel_coverage "$upper" "${extra[@]}" \
    --world "$world_file" --min-sensor-height 0.8 --output "$run/$view"
  python3 -m drone_inspection.frontier_3d "$upper" "$run/poses.jsonl" "${extra[@]}" \
    --tracking-reserve 0.15 --output "$run/$view/planner"
done
