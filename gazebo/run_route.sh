#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
px4=${PX4_DIR:-$HOME/PX4-Autopilot}
output=${1:-output/gazebo/route-$(date +%Y%m%d-%H%M%S)}
world=${2:-multilevel_inspection}
sensor=${3:-horizontal}
flight_options=()
mode=${4:-}
registered_onward=false
if [[ "$mode" == lidar-survey-east-wall-planned ]]; then
  mode=lidar-survey-east-wall
  registered_onward=true
fi
planner_trial=false
hover_trial=false
lidar_trial=false
case "$mode" in
  '') ;;
  survey-start) flight_options=(--survey-start) ;;
  gps-denied-hover) hover_trial=true ;;
  lidar-hover|lidar-leg|lidar-3d-leg|lidar-turn|lidar-survey|lidar-survey-north|lidar-survey-east|lidar-survey-far-side|lidar-survey-east-launch|lidar-survey-low-layer|lidar-survey-south-platform|lidar-survey-northwest|lidar-survey-south-edge|lidar-survey-beam-north|lidar-survey-east-wall|lidar-survey-south-partition|lidar-survey-beam-west) hover_trial=true; lidar_trial=true ;;
  planned-leg|planned-sortie|planned-vertical) planner_trial=true ;;
  *) echo "Unknown survey mode: $mode. See docs/px4-gazebo.md for supported modes." >&2; exit 1 ;;
esac
south_edge_pose=""
if [[ "$mode" == lidar-survey-south-edge ]]; then
  case "${SOUTH_EDGE_SIDE:-west}" in
    west) south_edge_pose=4.95,0.76,0.2,0,0,-2.35619449 ;;
    east) south_edge_pose=8.80,0.85,0.2,0,0,-0.78539816 ;;
    *) echo 'SOUTH_EDGE_SIDE must be west or east.' >&2; exit 1 ;;
  esac
fi
if [[ "$mode" == gps-denied-hover && "$sensor" != horizontal ]]; then
  echo 'The GPS-disabled hover uses the stock X500 with horizontal LiDAR.' >&2
  exit 1
fi
if "$lidar_trial" && [[ "$sensor" != multi-elevation ]]; then
  echo 'The LiDAR odometry trials require the multi-elevation LiDAR.' >&2
  exit 1
fi
case "$sensor" in
  horizontal|multi-elevation|dual-view) ;;
  *) echo 'Choose horizontal, multi-elevation, or dual-view.' >&2; exit 1 ;;
esac
case "$world" in
  multilevel_inspection|partitioned_inspection) ;;
  *) echo 'Choose multilevel_inspection or partitioned_inspection.' >&2; exit 1 ;;
esac
world_file="gazebo/worlds/$world.sdf"
if "$planner_trial"; then
  if [[ "$sensor" != multi-elevation ]]; then
    echo 'Planner flight trials require multi-elevation LiDAR.' >&2
    exit 1
  fi
  flight_options=(--survey-start --planned-leg-run "$output" --world "$world_file")
  if [[ "$mode" == planned-sortie || "$mode" == planned-vertical ]]; then flight_options+=(--leg-count 2); fi
  if [[ "$mode" == planned-vertical ]]; then flight_options+=(--vertical-only); fi
fi
rootfs="$px4/build/px4_sitl_default/rootfs"
if [[ ! -x "$px4/build/px4_sitl_default/bin/px4" || ! -d "$rootfs" ]]; then
  echo 'Build PX4 SITL and launch the stock Gazebo target once before running the route.' >&2
  exit 1
fi
mkdir -p "$(dirname "$output")"
mkdir "$output"
if pgrep -x px4 >/dev/null; then
  echo 'Close the running PX4 simulation before starting this test.' >&2
  exit 1
fi
if ss -H -lun 'sport = :14550' | grep -q .; then
  echo 'Close the ground station using UDP port 14550 before starting this test.' >&2
  exit 1
fi
px4_workdir=$rootfs
if [[ "$mode" == planned-sortie || "$mode" == planned-vertical ]] || "$hover_trial"; then
  px4_workdir=$(realpath "$output")/px4-sitl
  mkdir "$px4_workdir"
fi

export GZ_PARTITION="inspection_route_$$"
export PX4_GZ_MODELS="$px4/Tools/simulation/gz/models"
export GZ_SIM_RESOURCE_PATH="$PX4_GZ_MODELS${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
if [[ "$sensor" != horizontal ]]; then
  sensor_options=()
  if [[ "$sensor" == dual-view ]]; then sensor_options=(--dual-view); fi
  if "$lidar_trial"; then sensor_options=(--update-rate 15); fi
  case "$mode" in
    lidar-survey-far-side|lidar-survey-low-layer|lidar-survey-south-platform|lidar-survey-northwest|lidar-survey-south-edge|lidar-survey-beam-north|lidar-survey-east-wall|lidar-survey-south-partition|lidar-survey-beam-west)
      sensor_options+=(--full-azimuth) ;;
  esac
  python3 -m gazebo.prepare_multielevation "$PX4_GZ_MODELS" "$output/models" "${sensor_options[@]}"
  PX4_GZ_MODELS=$(realpath "$output/models")
fi
model=x500_lidar_2d_0
pose_topic="/world/$world/pose/info"
scan_topic="/world/$world/model/$model/link/link/sensor/lidar_2d_v2/scan"
replay_options=()
if [[ "$sensor" != horizontal ]]; then
  scan_topic=/inspection/lidar_3d
  replay_options=(--require-multielevation)
fi
if "$planner_trial"; then
  replay_options+=(--filter-self-returns --omit-diagonal-channels --ogre2-pixel-centers --steady-poses)
fi
capture_dir=$output
if "$registered_onward"; then capture_dir=$(mktemp -d /tmp/inspection-capture.XXXXXX); fi
scan_capture="$capture_dir/scans.jsonl"

archive_captures() {
  if "$registered_onward" && [[ -d "$capture_dir" ]]; then
    if [[ -f "$scan_capture" ]]; then mv -- "$scan_capture" "$output/scans.jsonl"; fi
    if [[ -f "$capture_dir/poses.jsonl" ]]; then mv -- "$capture_dir/poses.jsonl" "$output/poses.jsonl"; fi
    rmdir -- "$capture_dir"
  fi
}

pids=()
cleanup() {
  if ((${#pids[@]})); then
    kill -TERM "${pids[@]}" 2>/dev/null || true
    wait "${pids[@]}" 2>/dev/null || true
  fi
  archive_captures
}
trap cleanup EXIT
trap 'exit 130' INT TERM

gz sim -s -r --headless-rendering "$world_file" > "$output/gazebo.log" 2>&1 &
pids+=("$!")
(
  cd "$rootfs"
  export PX4_GZ_STANDALONE=1 PX4_GZ_WORLD=$world PX4_GZ_MODEL_POSE=1.25,1.25,0.2,0,0,0
  if "$lidar_trial"; then PX4_GZ_MODEL_POSE=1.25,1.25,0.2,0,0,-2.35619449; fi
  if [[ "$mode" == lidar-survey-east-launch ]]; then PX4_GZ_MODEL_POSE=8.25,2.25,0.2,0,0,-2.35619449; fi
  if [[ "$mode" == lidar-survey-low-layer ]]; then PX4_GZ_MODEL_POSE=1.25,3.25,0.2,0,0,-2.35619449; fi
  if [[ "$mode" == lidar-survey-south-platform ]]; then PX4_GZ_MODEL_POSE=4.35,0.70,0.2,0,0,-2.35619449; fi
  if [[ "$mode" == lidar-survey-northwest ]]; then PX4_GZ_MODEL_POSE=1.25,6.75,0.2,0,0,2.35619449; fi
  if [[ "$mode" == lidar-survey-beam-north ]]; then PX4_GZ_MODEL_POSE=3.10,6.40,0.2,0,0,2.35619449; fi
  if [[ "$mode" == lidar-survey-east-wall ]]; then PX4_GZ_MODEL_POSE=8.65,6.10,0.2,0,0,0.78539816; fi
  if [[ "$mode" == lidar-survey-south-partition ]]; then PX4_GZ_MODEL_POSE=5.00,0.81,0.2,0,0,-2.35619449; fi
  if [[ "$mode" == lidar-survey-beam-west ]]; then PX4_GZ_MODEL_POSE=0.89,5.91,0.2,0,0,2.35619449; fi
  if [[ -n "$south_edge_pose" ]]; then PX4_GZ_MODEL_POSE=$south_edge_pose; fi
  if [[ "$mode" == lidar-survey-far-side && "${CROSSING_ONLY:-0}" == 1 ]]; then
    PX4_GZ_MODEL_POSE=5.25,6.25,0.2,0,0,-2.35619449
  fi
  export PX4_SIM_MODEL=gz_x500_lidar_2d PX4_SYS_AUTOSTART=4013
  if "$hover_trial"; then
    export PX4_PARAM_EKF2_GPS_CTRL=0 PX4_PARAM_EKF2_EV_CTRL=3 PX4_PARAM_EKF2_HGT_REF=3
  fi
  if [[ "$px4_workdir" != "$rootfs" ]]; then
    export PX4_PARAM_SIM_BAT_DRAIN=300
    if [[ "$mode" == lidar-survey* ]]; then PX4_PARAM_SIM_BAT_DRAIN=900; fi
    exec ../bin/px4 -d -w "$px4_workdir" "$PWD/etc"
  fi
  exec ../bin/px4 -d
) > "$output/px4.log" 2>&1 &
pids+=("$!")
echo "Recording PX4 and Gazebo logs in $output"
echo "To attach the Gazebo GUI from Ubuntu: GZ_PARTITION=$GZ_PARTITION gz sim -g"

# Gazebo emits one JSON object per line. Capture both topics throughout the route.
stdbuf -oL gz topic -e -t "$pose_topic" --json-output > "$capture_dir/poses.jsonl" &
pose_pid=$!
pids+=("$pose_pid")
stdbuf -oL gz topic -e -t "$scan_topic" --json-output > "$scan_capture" &
scan_pid=$!
pids+=("$scan_pid")
capture_pids=("$pose_pid" "$scan_pid")
if [[ "$sensor" == dual-view ]]; then
  stdbuf -oL gz topic -e -t /inspection/lidar_lower --json-output > "$output/lower_scans.jsonl" &
  capture_pids+=("$!")
  pids+=("$!")
fi
flight_status=0
if "$hover_trial"; then
  hover_options=()
  if "$lidar_trial"; then hover_options=(--live-lidar); fi
  if [[ "$mode" == lidar-leg ]]; then hover_options+=(--horizontal-leg); fi
  if [[ "$mode" == lidar-3d-leg ]]; then hover_options+=(--three-axis-leg); fi
  if [[ "$mode" == lidar-turn ]]; then hover_options+=(--reference-wall-turn); fi
  if [[ "$mode" == lidar-survey ]]; then hover_options+=(--two-height-survey); fi
  if [[ "$mode" == lidar-survey-north ]]; then hover_options+=(--extended-survey); fi
  if [[ "$mode" == lidar-survey-east ]]; then hover_options+=(--east-survey); fi
  if [[ "$mode" == lidar-survey-far-side ]]; then
    if [[ "${CROSSING_ONLY:-0}" == 1 ]]; then
      hover_options+=(--crossing-only)
    else
      hover_options+=(--far-side-survey)
    fi
  fi
  if [[ "$mode" == lidar-survey-east-launch ]]; then hover_options+=(--east-launch-survey); fi
  if [[ "$mode" == lidar-survey-low-layer ]]; then hover_options+=(--low-layer-survey); fi
  if [[ "$mode" == lidar-survey-south-platform ]]; then hover_options+=(--south-platform-survey); fi
  if [[ "$mode" == lidar-survey-northwest ]]; then hover_options+=(--northwest-survey); fi
  if [[ "$mode" == lidar-survey-south-edge ]]; then hover_options+=(--south-edge-survey); fi
  if [[ "$mode" == lidar-survey-beam-north ]]; then hover_options+=(--beam-north-survey); fi
  if [[ "$mode" == lidar-survey-east-wall ]]; then hover_options+=(--east-wall-survey); fi
  if "$registered_onward"; then
    hover_options+=(--registered-onward-origin-enu 8.65 6.10 0 --registered-legs "${REGISTERED_LEGS:-1}" --scan-file "$scan_capture")
    if [[ "${REGISTERED_RANGE_AWARE:-0}" == 1 ]]; then hover_options+=(--range-aware-returns); fi
    if [[ "${REGISTERED_NEIGHBORING_TILES:-0}" == 1 ]]; then hover_options+=(--neighboring-tiles); fi
    if [[ "${REGISTERED_REPAIR_GRAZING:-0}" == 1 ]]; then hover_options+=(--repair-grazing); fi
    if [[ "${REGISTERED_REPAIR_WALLS:-0}" == 1 ]]; then hover_options+=(--repair-wall-returns); fi
    if [[ "${REGISTERED_RECONFIRM_CONFLICTS:-0}" == 1 ]]; then hover_options+=(--reconfirm-conflicts); fi
    if [[ "${REGISTERED_GLOBAL_VIEWS:-0}" == 1 ]]; then hover_options+=(--global-view-planner); fi
    if [[ "${REGISTERED_EVER_FREE_SURFACES:-0}" == 1 ]]; then hover_options+=(--ever-free-surface-exclusion); fi
    if [[ "${REGISTERED_STABLE_VERIFICATION:-0}" == 1 ]]; then hover_options+=(--stable-verification); fi
    if [[ "${REGISTERED_FULL_ROUTE:-0}" == 1 ]]; then hover_options+=(--registered-full-route); fi
  fi
  if [[ "$mode" == lidar-survey-south-partition ]]; then hover_options+=(--south-partition-survey); fi
  if [[ "$mode" == lidar-survey-beam-west ]]; then hover_options+=(--beam-west-survey); fi
  MAVLINK20=1 python3 -u -m drone_inspection.gps_denied_hover "$output" --dropout-s "${5:-2.4}" \
    "${hover_options[@]}" \
    2>&1 | tee "$output/route.log" || flight_status=$?
else
  python3 -u -m drone_inspection.sitl_route "${flight_options[@]}" 2>&1 | tee "$output/route.log" || flight_status=$?
fi
kill -TERM "${capture_pids[@]}" 2>/dev/null || true
wait "${capture_pids[@]}" 2>/dev/null || true
archive_captures
cleanup
pids=()
flight_log=$(sed -n 's/^.*Opened full log file: \(\.\/log\/[^[:space:]]*\.ulg\).*$/\1/p' "$output/px4.log" | tail -n 1)
if [[ -n "$flight_log" && -f "$px4_workdir/$flight_log" ]]; then
  cp "$px4_workdir/$flight_log" "$output/flight.ulg"
fi
if "$hover_trial"; then
  if [[ -f "$output/flight.ulg" && -f "$output/hover_events.json" ]]; then
    python3 -m drone_inspection.gps_denied_hover "$output" --score --world "$world_file"
  else
    echo 'Hover did not produce an event log and PX4 ULog.' >&2
    exit 1
  fi
  exit "$flight_status"
fi
if [[ "$sensor" == dual-view ]]; then
  bash gazebo/compare_views.sh "$output" "$world"
  python3 -m drone_inspection.clearance "$output/poses.jsonl" --world "$world_file" --output "$output"
  exit 0
fi
python3 -m drone_inspection.replay "$output/poses.jsonl" "$output/scans.jsonl" \
  --output "$output/beams.csv" "${replay_options[@]}"
python3 -m drone_inspection.clearance "$output/poses.jsonl" --world "$world_file" --output "$output"
if "$planner_trial"; then
  if [[ ! -f "$output/planner_leg.json" && ! -f "$output/planner_sortie.json" ]]; then
    echo 'No planner decision was recorded.' >&2
    exit 1
  fi
  python3 -m drone_inspection.planned_leg "$output" --world "$world_file"
  exit "$flight_status"
fi
if ((flight_status)); then exit "$flight_status"; fi
python3 -m drone_inspection.voxel_coverage "$output/beams.csv" --world "$world_file" --min-sensor-height 0.8 --output "$output"
