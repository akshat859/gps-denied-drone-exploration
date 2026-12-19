"""Score log-derived constant-position Offboard windows, including planning holds."""
import argparse
import json
import math
import shutil
import sys
from bisect import bisect_right
from pathlib import Path
from tempfile import TemporaryDirectory

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from drone_inspection.clearance import read_trajectory
from drone_inspection.gps_denied_hover import interpolate_position
from drone_inspection.sitl_route import ned_delta
from drone_inspection.vertical_trial import TRACKING_RESERVE_M


def main():
    from pyulog import ULog
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    events = json.loads((args.run / "hover_events.json").read_text())
    with TemporaryDirectory(prefix="inspection-hover-log-") as scratch:
        local = Path(scratch) / "flight.ulg"
        shutil.copyfile(args.run / "flight.ulg", local)
        log = ULog(str(local), ["trajectory_setpoint", "vehicle_control_mode", "vehicle_land_detected"])
    setpoints = log.get_dataset("trajectory_setpoint").data
    modes = log.get_dataset("vehicle_control_mode").data
    landed = log.get_dataset("vehicle_land_detected").data
    truth = read_trajectory(args.run / "poses.jsonl", complete_lines_only=True)
    origin = interpolate_position(truth, events["lidar_origin_ns"])
    settled = []
    if "leg_start_ns" in events:
        # The initial run_leg starts immediately after the startup settle.
        settled.append((events["leg_start_ns"], tuple(events["leg_start_ned_m"])))

    def collect_settled(value):
        if isinstance(value, dict):
            if "leg_settled_ns" in value and "leg_end_ned_m" in value:
                settled.append((value["leg_settled_ns"], tuple(value["leg_end_ned_m"])))
            for child in value.values():
                collect_settled(child)
        elif isinstance(value, list):
            for child in value:
                collect_settled(child)
    collect_settled(events)

    def active(stamp):
        mi = bisect_right(modes["timestamp"], stamp//1000) - 1
        li = bisect_right(landed["timestamp"], stamp//1000) - 1
        return (mi >= 0 and li >= 0 and bool(modes["flag_control_offboard_enabled"][mi])
                and not bool(landed["landed"][li]))

    groups, group = [], []
    for i,t in enumerate(setpoints["timestamp"]):
        stamp = int(t)*1000
        position = tuple(float(setpoints[f"position[{axis}]"][i]) for axis in range(3))
        valid = all(map(math.isfinite, position)) and active(stamp)
        if group and (not valid or math.dist(group[-1][1], position) > 1e-6 or stamp-group[-1][0] > 500_000_000):
            groups.append(group)
            group = []
        if valid:
            group.append((stamp,position))
    if group:
        groups.append(group)
    rows = []
    for group in groups:
        start, end, target = group[0][0], group[-1][0], group[0][1]
        if end-start < 2_000_000_000:
            continue
        all_samples = [(t, ned_delta(tuple(p-o for p,o in zip(point,origin))))
                   for t,point in truth if start <= t <= end and active(t)]
        if not all_samples:
            raise ValueError("constant-position window has no active recorded truth samples")
        markers = [t for t,p in settled if start-500_000_000 <= t <= end and math.dist(p,target) <= 1e-5]
        steady_start = max(start,min(markers)) if markers else None
        samples = [(t,p) for t,p in all_samples if steady_start is not None and t >= steady_start]
        peak = max(samples, key=lambda sample:math.dist(sample[1],target)) if samples else None
        error = math.dist(peak[1],target) if peak else None
        rows.append(dict(start_ns=start, end_ns=end, duration_s=(end-start)/1e9, target_ned_m=target,
                         entire_window_maximum_including_arrival_m=max(math.dist(p,target) for _,p in all_samples),
                         settled_start_ns=steady_start, settled_duration_s=(end-steady_start)/1e9 if samples else 0,
                         truth_samples=len(samples), maximum_settled_distance_to_target_m=error,
                         peak_ns=peak[0] if peak else None,
                         passed=error <= TRACKING_RESERVE_M if samples else None))
    scored = [row for row in rows if row["passed"] is not None]
    assert scored, "no constant-position windows with recorded settling events found"
    result = dict(run=str(args.run), scoring_only=True, interval_source="logged constant finite position setpoints while airborne in Offboard",
                  minimum_window_s=2, maximum_allowed_setpoint_logging_gap_s=.5,
                  boundary_limitations="logged setpoints, not a complete live-command trace; windows end at the last equal logged setpoint",
                  limit_m=TRACKING_RESERVE_M, constant_windows=len(rows), settled_windows=len(scored),
                  total_settled_window_s=sum(r["settled_duration_s"] for r in scored),
                  maximum_settled_distance_to_target_m=max(r["maximum_settled_distance_to_target_m"] for r in scored),
                  unscored_arrival_only_windows=sum(r["passed"] is None for r in rows),
                  passed=all(r["passed"] for r in scored), details=rows)
    (args.output / "constant-hovers.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({k:v for k,v in result.items() if k != "details"}, indent=2))


if __name__ == "__main__":
    main()
