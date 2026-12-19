"""Select and score planner-guided legs in the local Gazebo inspection room."""

import argparse
import csv
import json
import math
from dataclasses import dataclass, field
from hashlib import sha256
from itertools import pairwise, product
from pathlib import Path
from time import monotonic

from .clearance import AIRFRAME_RADIUS_M, obstacle_distance, read_trajectory
from .conflict_trial import MAX_HANDOFF_SCAN_AGE_NS, ScanHistory, VIEW_RANGE_M
from .frontier import box_distance
from .frontier_3d import center, newly_visible_frontiers, plan
from .multilevel import free_voxels, read_room
from .replay import LIDAR_OFFSET, MAX_SKEW_NS, MODEL, TURN_WINDOW_NS, replay, timestamp_ns
from .stage1 import CELL_SIZE_M, grid_cells_along
from .vertical_trial import ROUTE_BUDGET_M, TRACKING_RESERVE_M, clearance_bound
from .voxel_coverage import combined_evidence, scan_evidence, write_map

FREE_INTERIOR_MARGIN_M = 0.08
MOTION_THRESHOLD_M = 0.02
MOTION_SUSTAIN_NS = 150_000_000


def mapping_evidence(beams, *, observe_return=None):
    return scan_evidence(beams, 0.8, FREE_INTERIOR_MARGIN_M, grid_faces=True, observe_return=observe_return)


def read_capture(path, offset, through_ns):
    messages = []
    with path.open("rb") as file:
        file.seek(offset)
        while (line := file.readline()).endswith(b"\n"):
            if line.strip():
                message = json.loads(line)
                if timestamp_ns(message) > through_ns:
                    break
                messages.append(message)
            offset = file.tell()
    return messages, offset


@dataclass
class MappingState:
    pose_offset: int = 0
    scan_offset: int = 0
    recent_poses: list = field(default_factory=list)
    history: ScanHistory = field(default_factory=ScanHistory)
    last_scan_ns: int | None = None
    accepted_scans: int = 0


def map_digest(free, blocked):
    return sha256(json.dumps((sorted(free), sorted(blocked))).encode("ascii")).hexdigest()


def first_leg(path):
    """Keep the grid connector and the first run along a single grid axis."""
    if len(path) <= 2:
        return path
    start = 0 if all(value % CELL_SIZE_M == CELL_SIZE_M / 2 for value in path[0]) else 1
    direction = tuple(b - a for a, b in zip(path[start], path[start + 1], strict=True))
    end = start + 1
    while end + 1 < len(path):
        if tuple(b - a for a, b in zip(path[end], path[end + 1], strict=True)) != direction:
            break
        end += 1
    return (*path[:start + 1], path[end])


def captured_position(run: Path, time_ns: int):
    # Read a bounded tail so a longer capture does not block the setpoint loop.
    with (run / "poses.jsonl").open("rb") as file:
        size = file.seek(0, 2)
        # Keep a bounded window that also covers brief delays in PX4 telemetry.
        offset = max(0, size - 262144)
        file.seek(offset)
        lines = file.read(size - offset).split(b"\n")
    for line in reversed(lines[int(offset > 0):-1]):
        if not line:
            continue
        message = json.loads(line)
        stamp = timestamp_ns(message)
        if stamp > time_ns:
            continue
        if time_ns - stamp > MAX_SKEW_NS:
            break
        for model in message["pose"]:
            if model.get("name") == MODEL:
                position = model.get("position", {})
                point = tuple(float(position.get(axis, 0)) for axis in "xyz")
                return point if all(map(math.isfinite, point)) else None


def select(run: Path, handoff_ns: int, output: Path, state: MappingState, vertical_only=False):
    started = monotonic()
    new_poses, state.pose_offset = read_capture(run / "poses.jsonl", state.pose_offset, handoff_ns)
    poses = state.recent_poses + new_poses
    anchor = next(((timestamp_ns(message), model.get("position", {}))
                   for message in reversed(poses) for model in message["pose"] if model.get("name") == MODEL), None)
    if anchor is None or handoff_ns - anchor[0] > MAX_SKEW_NS:
        return "stale_pose", (), set(), state, {}
    position = tuple(float(anchor[1].get(axis, 0)) for axis in "xyz")
    if not all(map(math.isfinite, position)):
        return "invalid_pose", (), set(), state, {}
    scans, state.scan_offset = read_capture(run / "scans.jsonl", state.scan_offset, handoff_ns - MAX_SKEW_NS)
    if not scans:
        return "no_new_scans", (), set(), state, {}
    # The next batch can need poses on either side of its first scan and an older
    # pose to check attitude stability. Keep that overlap across the file cursor.
    retain_after = timestamp_ns(scans[-1]) - TURN_WINDOW_NS - 2 * MAX_SKEW_NS
    state.recent_poses = [pose for pose in poses if timestamp_ns(pose) >= retain_after]
    # Keep the nearest pose used in projection on the same side of the handoff.
    beams = output / "handoff_beams.csv"
    try:
        replay(poses, scans, beams,
               require_multielevation=True, filter_self_returns=True, omit_diagonal_channels=True,
               ogre2_pixel_centers=True, steady_poses=True)
    except ValueError as error:
        return f"handoff_replay_failed: {error}", (), set(), state, {}
    reused_scans = state.accepted_scans
    for scan_ns, free, hits in mapping_evidence(beams):
        if state.last_scan_ns is not None and scan_ns <= state.last_scan_ns:
            return "nonmonotonic_mapping_scan", (), set(), state, {}
        state.history.update(free, hits)
        state.last_scan_ns = scan_ns
        state.accepted_scans += 1
    if state.last_scan_ns is None or handoff_ns - state.last_scan_ns > MAX_HANDOFF_SCAN_AGE_NS:
        return "stale_observation", (), set(), state, {}
    mapped, blocked = state.history.classify(3, 3)
    outcome, path = plan(position, mapped, blocked, ROUTE_BUDGET_M, AIRFRAME_RADIUS_M + TRACKING_RESERVE_M,
                         view_range_m=VIEW_RANGE_M, sensor_height_m=LIDAR_OFFSET[2], vertical_only=vertical_only)
    metrics = {"reused_mapping_scans": reused_scans, "new_mapping_scans": state.accepted_scans - reused_scans,
               "new_raw_scans": len(scans), "handoff_map_sha256": map_digest(mapped, blocked),
               "mapping_and_planning_wall_s": monotonic() - started}
    if vertical_only and path:
        metrics["predicted_new_frontier_voxels"] = len(newly_visible_frontiers(
            path, mapped, blocked, VIEW_RANGE_M, LIDAR_OFFSET[2]))
    return outcome, path, mapped, state, metrics


def landing_column_clear(path, obstacles):
    """Check a vertical landing from any XY position along the simulator leg."""
    radius = AIRFRAME_RADIUS_M + TRACKING_RESERVE_M
    return all(box_distance(a[:2], b[:2], low[:2], high[:2]) >= radius
               for a, b in pairwise(path) for low, high in obstacles
               if low[2] <= max(a[2], b[2]) + radius)


def point_segment_distance(point, start, end):
    delta = tuple(b - a for a, b in zip(start, end, strict=True))
    length_squared = sum(step * step for step in delta)
    if length_squared == 0:
        return math.dist(point, start)
    fraction = sum((p - a) * step for p, a, step in zip(point, start, delta, strict=True)) / length_squared
    nearest = tuple(a + min(1.0, max(0.0, fraction)) * step for a, step in zip(start, delta, strict=True))
    return math.dist(point, nearest)


def vertical_motion(segments, poses):
    results = []
    for segment in segments:
        start, target = segment["start_m"], segment["target_m"]
        if not segment["vertical_grid_segment"]:
            continue
        command = segment["first_ramp_setpoint_ns"]
        baseline = segment["position_at_first_setpoint_m"][2]
        direction = math.copysign(1, target[2] - start[2])
        first_motion = None
        observed = [(t, p) for t, p in poses if command < t <= segment["settled_ns"]]
        for time, point in observed:
            if direction * (point[2] - baseline) < MOTION_THRESHOLD_M:
                first_motion = None
                continue
            if first_motion is None:
                first_motion = time
            if time - first_motion >= MOTION_SUSTAIN_NS:
                break
        else:
            first_motion = None
        results.append(dict(segment, commanded_altitude_change_m=target[2] - start[2],
                            sampled_altitude_change_m=observed[-1][1][2] - baseline if observed else None,
                            motion_detected_ns=first_motion,
                            setpoint_to_motion_sim_s=(first_motion - command) / 1e9 if first_motion else None))
    return results


def sampled_airframe_clearance(observed, room, obstacles):
    shell = min(min(p, side - p) for position in observed for p, side in zip(position, room, strict=True))
    interior = min((obstacle_distance(position, box) for position in observed for box in obstacles),
                   default=math.inf)
    return min(shell, interior) - AIRFRAME_RADIUS_M


def write_coverage(run, room, observed, history, initial):
    free, blocked = history.classify(3, 3)
    traversed = set().union(*(grid_cells_along(a, b) for a, b in pairwise(observed)))
    with (run / "planner_leg_voxels.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(("x_m", "y_m", "z_m", "state_at_survey_end", "confirmed_free_at_departure",
                         "free_scans", "return_scans", "traversed_during_leg"))
        for voxel in product(*(range(round(size / CELL_SIZE_M)) for size in room)):
            state = "free" if voxel in free else "return" if voxel in blocked else "unknown"
            writer.writerow((*center(voxel), state, int(voxel in initial), history.free[voxel],
                             history.returns[voxel], int(voxel in traversed)))
    write_map(run / "planner_leg_coverage.svg", room, free, blocked, traversed=traversed)
    return traversed


def score_leg(run: Path, output: Path, room, obstacles, reference, poses):
    result = json.loads((output / "planner_leg.json").read_text(encoding="utf-8"))
    if result["outcome"] != "leg_completed":
        print(f"Planner leg outcome: {result['outcome']}")
        result["passed"] = False
        (output / "planner_leg_score.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
        return result
    path = tuple(map(tuple, result["path_m"]))
    leg_poses = [(t, p) for t, p in poses if result["start_ns"] <= t <= result["end_ns"]]
    observed = [p for _, p in leg_poses]
    if len(observed) < 2:
        raise ValueError("missing Gazebo poses during the planner leg")
    tracking = [min(point_segment_distance(p, a, b) for a, b in pairwise(path)) for p in observed]
    sampled_clearance = sampled_airframe_clearance(observed, room, obstacles)
    history = ScanHistory()
    initial = set()
    false_free = set()
    latest_handoff_scan = None
    handoff_free = set()
    handoff_blocked = set()
    handoff_scan_count = 0
    accepted_scans = 0
    beams = run / "beams.csv"
    evidence = mapping_evidence(beams) if result.get("ogre2_mapping") else combined_evidence(beams, 0.8, grid_faces=True)
    for time, free, hits in evidence:
        if time > result["scan_end_ns"] - MAX_SKEW_NS:
            break
        accepted_scans += 1
        history.update(free, hits)
        current, blocked = history.classify(3, 3)
        false_free.update(current - reference)
        if time <= result["handoff_ns"] - MAX_SKEW_NS:
            latest_handoff_scan = time
            handoff_free = current
            handoff_blocked = blocked
            handoff_scan_count = accepted_scans
        if time <= result["start_ns"] - MAX_SKEW_NS:
            initial = current
    final, blocked = history.classify(3, 3)
    new_free = (final - initial) & reference
    altitude_changes = vertical_motion(result.get("segments", ()), poses)
    traversed = write_coverage(output, room, observed, history, initial)
    pose_times = [result["start_ns"], *(time for time, _ in leg_poses), result["end_ns"]]
    result.update(pose_samples=len(observed), maximum_cross_track_error_m=max(tracking),
                  maximum_pose_gap_ms=max(b - a for a, b in pairwise(pose_times)) / 1_000_000,
                  arrival_error_m=math.dist(observed[-1], path[-1]),
                  minimum_sampled_airframe_clearance_m=sampled_clearance,
                  planned_geometry_clearance_m=clearance_bound(path, room, obstacles),
                  planned_distance_m=sum(math.dist(a, b) for a, b in pairwise(path)),
                  sampled_leg_distance_m=sum(math.dist(a, b) for a, b in pairwise(observed)),
                  leg_duration_sim_s=(result["end_ns"] - result["start_ns"]) / 1e9,
                  handoff_to_leg_start_sim_s=(result["start_ns"] - result["handoff_ns"]) / 1e9,
                  latest_handoff_scan_to_leg_start_sim_s=(result["start_ns"] - latest_handoff_scan) / 1e9
                  if latest_handoff_scan is not None else None,
                  latest_handoff_scan_ns=latest_handoff_scan,
                  handoff_mapping_scans=handoff_scan_count,
                  replay_confirmed_free_voxels_at_handoff=len(handoff_free),
                  accepted_mapping_scans=accepted_scans,
                  vehicle_center_voxels_traversed_during_leg=len(traversed),
                  confirmed_free_voxels_not_traversed_during_leg=len((final & reference) - traversed),
                  reference_free_voxels_with_no_scan_evidence=len(reference - history.free.keys() - history.returns.keys()),
                  unresolved_reference_free_voxels=len(reference - final - blocked),
                  repeat_free_voxel_observations=sum(history.free[voxel] - 1 for voxel in final & reference),
                  newly_observed_reference_free_voxels=len(new_free),
                  reference_free_voxels_no_longer_confirmed=len((initial - final) & reference),
                  reference_free_before=len(initial & reference), reference_free_after=len(final & reference),
                  reference_free_total=len(reference), false_free_after=len(final - reference),
                  distinct_false_free_voxels=len(false_free))
    if "handoff_map_sha256" in result:
        result["handoff_map_matches_full_replay"] = (
            result["handoff_map_sha256"] == map_digest(handoff_free, handoff_blocked)
            and handoff_scan_count == result["reused_mapping_scans"] + result["new_mapping_scans"])
    if "predicted_new_frontier_voxels" in result:
        survey_poses = [p for t, p in poses if result["end_ns"] < t <= result["scan_end_ns"]]
        result.update(vertical_segments=altitude_changes, motion_threshold_m=MOTION_THRESHOLD_M,
                      motion_sustain_sim_s=MOTION_SUSTAIN_NS / 1e9,
                      destination_survey_sampled_clearance_m=sampled_airframe_clearance(survey_poses, room, obstacles)
                      if survey_poses else None,
                      newly_free_voxels_by_layer_m={f"{layer * CELL_SIZE_M:g}": sum(v[2] == layer for v in new_free)
                                                   for layer in sorted({v[2] for v in new_free})})
    result["passed"] = (max(tracking) <= TRACKING_RESERVE_M and sampled_clearance >= TRACKING_RESERVE_M
                        and result["arrival_error_m"] <= TRACKING_RESERVE_M and not false_free
                        and result.get("handoff_map_matches_full_replay", True))
    if "predicted_new_frontier_voxels" in result:
        result["passed"] = (result["passed"] and bool(altitude_changes)
                            and all(segment["motion_detected_ns"] is not None for segment in altitude_changes)
                            and result["destination_survey_sampled_clearance_m"] is not None
                            and result["destination_survey_sampled_clearance_m"] >= TRACKING_RESERVE_M)
    (output / "planner_leg_score.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({key: value for key, value in result.items() if key not in ("path_m", "candidate_path_m")}, indent=2))
    return result


def score(run: Path, world: Path):
    room, obstacles = read_room(world)
    reference = free_voxels(room, obstacles)
    poses = read_trajectory(run / "poses.jsonl")
    if (run / "planner_leg.json").exists():
        return score_leg(run, run, room, obstacles, reference, poses)["passed"]

    sortie = json.loads((run / "planner_sortie.json").read_text(encoding="utf-8"))
    results = [score_leg(run, run / directory, room, obstacles, reference, poses) for directory in sortie["legs"]]
    completed = [leg for leg in results if leg["outcome"] == "leg_completed"]
    ordered_handoffs = all(a["scan_end_ns"] <= b["handoff_ns"] < b["start_ns"]
                           for a, b in pairwise(completed))
    fresh_replans = all(b["latest_handoff_scan_ns"] is not None
                        and a["end_ns"] < b["latest_handoff_scan_ns"]
                        <= b["handoff_ns"] - MAX_SKEW_NS for a, b in pairwise(completed))
    summary = dict(sortie, completed_legs=len(completed), ordered_handoffs=ordered_handoffs,
                   fresh_replans=fresh_replans,
                   leg_scores=results, passed=len(completed) == sortie["requested_legs"]
                   and ordered_handoffs and fresh_replans and all(leg["passed"] for leg in results))
    if completed:
        summary.update(reference_free_before=completed[0]["reference_free_before"],
                       reference_free_after=completed[-1]["reference_free_after"],
                       reference_free_total=len(reference),
                       net_confirmed_free_voxels=completed[-1]["reference_free_after"] - completed[0]["reference_free_before"])
    (run / "planner_sortie_score.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(f"Completed {len(completed)}/{sortie['requested_legs']} planner legs. Passed: {summary['passed']}")
    return summary["passed"]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--world", type=Path, required=True)
    args = parser.parse_args()
    raise SystemExit(0 if score(args.run, args.world) else 1)
