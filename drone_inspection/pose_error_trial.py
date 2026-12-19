"""Replay a completed inspection sortie with controlled translation and heading drift."""

import argparse
import csv
import json
import math
from bisect import bisect_right
from itertools import groupby
from pathlib import Path

from .clearance import AIRFRAME_RADIUS_M, read_trajectory
from .conflict_trial import MAX_HANDOFF_SCAN_AGE_NS, VIEW_RANGE_M, ScanHistory
from .frontier_3d import plan, swept_cells
from .multilevel import free_voxels, read_room
from .planned_leg import FREE_INTERIOR_MARGIN_M, first_leg, landing_column_clear
from .replay import LIDAR_OFFSET, MAX_SKEW_NS
from .stage1 import CELL_SIZE_M
from .vertical_trial import ROUTE_BUDGET_M, TRACKING_RESERVE_M, clearance_bound
from .voxel_coverage import ray_evidence


def drift_fraction(time_ns, start_ns, end_ns):
    return max(0.0, min(1.0, (time_ns - start_ns) / (end_ns - start_ns)))


def drifted_point(point, pivot, east_error, angle):
    """Rotate about the measured vehicle center, then shift east."""
    if angle == 0:
        return point[0] + east_error, point[1], point[2]
    dx, dy = point[0] - pivot[0], point[1] - pivot[1]
    c, s = math.cos(angle), math.sin(angle)
    return pivot[0] + east_error + c * dx - s * dy, pivot[1] + s * dx + c * dy, point[2]


def observations(beams, positions, start_ns, end_ns, east_m, yaw_deg):
    with beams.open(encoding="utf-8", newline="") as file:
        for time, rows in groupby(csv.DictReader(file), lambda row: int(row["scan_time_ns"])):
            if time > end_ns - MAX_SKEW_NS:
                break
            first = next(rows)
            origin = tuple(float(first[f"sensor_{axis}_m"]) for axis in "xyz")
            if origin[2] < 0.8:
                continue
            pose_time = int(first["pose_time_ns"])
            pivot = positions[pose_time]
            fraction = drift_fraction(pose_time, start_ns, end_ns)
            east, yaw = fraction * east_m, math.radians(fraction * yaw_deg)
            sensor = drifted_point(origin, pivot, east, yaw)
            free, hits = set(), set()
            for row in (first, *rows):
                endpoint = tuple(float(row[f"endpoint_{axis}_m"]) for axis in "xyz")
                endpoint = drifted_point(endpoint, pivot, east, yaw)
                crossed, hit = ray_evidence(sensor, endpoint, row["hit"] == "1", FREE_INTERIOR_MARGIN_M, True)
                free.update(crossed)
                if hit is not None:
                    hits.add(hit)
            yield time, free, hits


def handoff(leg, poses, truth, history, last_scan, room, obstacles):
    time = leg["handoff_ns"]
    i = bisect_right(poses, time, key=lambda sample: sample[0]) - 1
    if i < 0 or time - poses[i][0] > MAX_SKEW_NS or last_scan is None or time - last_scan > MAX_HANDOFF_SCAN_AGE_NS:
        return {"outcome": "stale_input"}
    pose_time, estimate = poses[i]
    reference_index = bisect_right(truth, pose_time, key=lambda sample: sample[0]) - 1
    if reference_index < 0 or pose_time - truth[reference_index][0] > MAX_SKEW_NS:
        return {"outcome": "missing_reference_pose"}
    _, reference_pose = truth[reference_index]
    error = tuple(a - b for a, b in zip(estimate, reference_pose, strict=True))
    free, blocked = history.classify(3, 3)
    radius = AIRFRAME_RADIUS_M + TRACKING_RESERVE_M
    missing = swept_cells(estimate, estimate, radius) - free
    outcome, candidate = plan(estimate, free, blocked, ROUTE_BUDGET_M, radius, view_range_m=VIEW_RANGE_M,
                              sensor_height_m=LIDAR_OFFSET[2], vertical_only=bool(leg.get("vertical_segments")))
    path = first_leg(candidate)
    physical_path = tuple(tuple(p - e for p, e in zip(point, error, strict=True)) for point in path)
    bound = clearance_bound(physical_path, room, obstacles) if path else None
    return {"outcome": outcome, "estimated_pose_m": estimate, "position_error_m": error,
            "unknown_envelope_voxels": len(missing - blocked), "blocked_envelope_voxels": len(missing & blocked),
            "blocked_envelope_indices": sorted(missing & blocked),
            "candidate_waypoints_m": candidate, "physical_first_leg_clearance_m": bound,
            "physical_first_leg_landing_column_clear": landing_column_clear(physical_path, obstacles) if path else None,
            "proposal_below_reserve": bound is not None and bound < TRACKING_RESERVE_M}


def recorded_legs(run):
    sortie = json.loads((run / "planner_sortie_score.json").read_text(encoding="utf-8"))
    legs = sortie["leg_scores"]
    if not sortie["passed"] or len(legs) != 2:
        raise ValueError("expected a completed two-leg sortie")
    return legs


def evaluate(legs, truth, estimated, evidence, world):
    room, obstacles = read_room(world)
    reference = free_voxels(room, obstacles)
    history = ScanHistory()
    pending = iter(legs)
    leg = next(pending, None)
    decisions, ever_false = [], set()
    last_scan = None
    for time, free, hits in evidence:
        if time > legs[-1]["scan_end_ns"] - MAX_SKEW_NS:
            break
        while leg and time > leg["handoff_ns"] - MAX_SKEW_NS:
            decisions.append(handoff(leg, estimated, truth, history, last_scan, room, obstacles))
            leg = next(pending, None)
        history.update(free, hits)
        ever_false.update(history.classify(3, 3)[0] - reference)
        last_scan = time
    if leg is not None:
        raise ValueError("capture ended before a handoff could be scored")
    final, _ = history.classify(3, 3)
    outside = {v for v in ever_false if any(not 0 <= i * CELL_SIZE_M < size for i, size in zip(v, room, strict=True))}
    return {"handoffs": decisions,
              "confirmed_reference_free": len(final & reference), "reference_free_total": len(reference),
              "occupied_ever_marked_free": len(ever_false - outside), "outside_ever_marked_free": len(outside),
              "false_free_at_survey_end": len(final - reference)}


def compare(run, world, output, east_m, yaw_deg):
    legs = recorded_legs(run)
    poses = read_trajectory(run / "poses.jsonl")
    start_ns, end_ns = legs[0]["handoff_ns"], legs[-1]["scan_end_ns"]
    estimated = [(t, (x + east_m * drift_fraction(t, start_ns, end_ns), y, z)) for t, (x, y, z) in poses]
    evidence = observations(run / "beams.csv", dict(poses), start_ns, end_ns, east_m, yaw_deg)
    result = evaluate(legs, poses, estimated, evidence, world)
    result.update(east_drift_at_survey_end_m=east_m, yaw_drift_at_survey_end_deg=yaw_deg,
                  drift_start_ns=start_ns, drift_end_ns=end_ns)
    for leg, decision in zip(legs, result["handoffs"], strict=True):
        fraction = drift_fraction(leg["handoff_ns"], start_ns, end_ns)
        decision.update(east_error_m=east_m * fraction, yaw_error_deg=yaw_deg * fraction)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({key: value for key, value in result.items() if key != "handoffs"}))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--world", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--east-m", type=float, default=0)
    parser.add_argument("--yaw-deg", type=float, default=0)
    args = parser.parse_args()
    if not all(map(math.isfinite, (args.east_m, args.yaw_deg))):
        parser.error("pose errors must be finite")
    compare(args.run, args.world, args.output, args.east_m, args.yaw_deg)


if __name__ == "__main__":
    main()
