"""Compare occupancy rules on recorded indoor scans without commanding flight."""

import argparse
import csv
import json
from bisect import bisect_left, bisect_right
from collections import Counter
from itertools import pairwise
from math import dist
from pathlib import Path

from .clearance import AIRFRAME_RADIUS_M, read_trajectory
from .frontier_3d import center, newly_visible_frontiers, plan, swept_cells
from .multilevel import Box, Point3, Voxel, free_voxels, read_room
from .replay import LIDAR_OFFSET, MAX_SKEW_NS
from .stage1 import CELL_SIZE_M
from .vertical_trial import ROUTE_BUDGET_M, TRACKING_RESERVE_M, clearance_bound, first_return
from .voxel_coverage import FREE_CELL_MARGIN_M, combined_evidence

RULES = ((0, 1), (3, 1), (5, 1), (3, 3), (5, 3))
MAX_HANDOFF_SCAN_AGE_NS = 250_000_000  # One 5 Hz scan period plus timestamp allowance.
VIEW_RANGE_M = 5.0


class ScanHistory:
    """Keep scan counts and free confirmations since the most recent return."""

    def __init__(self):
        self.free: Counter[Voxel] = Counter()
        self.returns: Counter[Voxel] = Counter()
        self.confirmations: Counter[Voxel] = Counter()

    def update(self, free: set[Voxel], hits: set[Voxel]) -> None:
        self.free.update(free - hits)
        self.returns.update(hits)
        for voxel in hits:
            self.confirmations.pop(voxel, None)
        self.confirmations.update(voxel for voxel in free - hits if self.returns[voxel] > 0)

    def classify(self, required: int, minimum_free: int = 1) -> tuple[set[Voxel], set[Voxel]]:
        blocked = {voxel for voxel, count in self.returns.items()
                   if required == 0 or count > 1 or self.confirmations[voxel] < required}
        return {voxel for voxel, count in self.free.items() if count >= minimum_free and voxel not in blocked}, blocked


def write_handoff(output: Path, time: int, scan_time: int, trajectory: list[tuple[int, Point3]],
                  history: ScanHistory, room: Point3, obstacles: tuple[Box, ...],
                  reference: set[Voxel], ever_false: set[Voxel], *, look_ahead: bool = False) -> bool:
    index = bisect_right(trajectory, time, key=lambda pose: pose[0])
    if index == 0:
        raise ValueError("no recorded pose at or before the handoff")
    pose_time, position = trajectory[index - 1]
    radius = AIRFRAME_RADIUS_M + TRACKING_RESERVE_M
    mapped, blocked = history.classify(3, 3)
    envelope = swept_cells(position, position, radius)
    if time - pose_time > MAX_SKEW_NS:
        outcome, path = "no_matching_pose", ()
    elif time - scan_time > MAX_HANDOFF_SCAN_AGE_NS:
        outcome, path = "stale_scan", ()
    else:
        outcome, path = plan(position, mapped, blocked, ROUTE_BUDGET_M, radius,
                             view_range_m=VIEW_RANGE_M if look_ahead else None, sensor_height_m=LIDAR_OFFSET[2])
    bound = clearance_bound(path, room, obstacles) if path else None
    passed = bound is not None and bound >= TRACKING_RESERVE_M and not ever_false
    result = {
        "passed": passed, "handoff_time_ns": time, "pose_time_ns": pose_time, "last_scan_time_ns": scan_time,
        "view_model": "line_of_sight" if look_ahead else "nearby_frontier",
        "pose_m": position, "outcome": outcome, "unknown_start_voxels": len(envelope - mapped - blocked),
        "return_start_voxels": len(envelope & blocked), "false_free_voxels_before_handoff": len(ever_false),
        "reference_free_observed": len(mapped & reference),
        "reference_free_total": len(reference), "candidate_waypoints_m": path,
        "route_length_m": sum(dist(a, b) for a, b in pairwise(path)), "geometry_clearance_beyond_airframe_m": bound,
    }
    if look_ahead and path:
        targets = newly_visible_frontiers(path, mapped, blocked, VIEW_RANGE_M, LIDAR_OFFSET[2])
        goal = (*path[-1][:2], path[-1][2] + LIDAR_OFFSET[2])
        visible = 0
        for voxel in targets & reference:
            point = center(voxel)
            length = dist(goal, point)
            direction = tuple((b - a) / length for a, b in zip(goal, point, strict=True))
            visible += first_return(goal, direction, room, obstacles) >= length
        result.update(predicted_new_view_voxels=len(targets), reference_visible_free_voxels=visible)
        passed = passed and visible > 0
        result["passed"] = passed
    (output / "handoff.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    return passed


def compare(beams: Path, poses: Path, world: Path, output: Path, lower_beams: Path | None = None,
            *, grid_faces: bool = False, free_margin: float = FREE_CELL_MARGIN_M,
            handoff_ns: int | None = None, look_ahead: bool = False):
    room, obstacles = read_room(world)
    reference = free_voxels(room, obstacles)
    trajectory = read_trajectory(poses)
    if not trajectory:
        raise ValueError("no vehicle poses in capture")
    times = [time for time, _ in trajectory]
    output.mkdir(parents=True, exist_ok=True)
    history = ScanHistory()
    counts = {rule: Counter() for rule in RULES}
    bounds: dict[tuple[int, int], float] = {}
    ever_false = {rule: set() for rule in RULES}
    repeated_free_returns = 0
    geometry_blocked = 0
    next_check, last_scan, scans = 0, -1, 0
    handoff_passed = False
    last_used_scan = -1
    with (output / "checkpoints.csv").open("w", newline="", encoding="utf-8") as file, \
         (output / "proposals.csv").open("w", newline="", encoding="utf-8") as route_file:
        writer, routes = csv.writer(file), csv.writer(route_file)
        writer.writerow(("scan_time_ns", "free_confirmations", "minimum_free_scans", "x_m", "y_m", "z_m", "outcome",
                         "reference_free_observed", "false_free", "start_unknown_voxels",
                         "start_return_voxels", "repeated_returns_in_reference_free_start_voxels",
                         "route_m", "geometry_bound_m"))
        routes.writerow(("scan_time_ns", "free_confirmations", "minimum_free_scans", "index", "x_m", "y_m", "z_m"))
        for time, free, hits in combined_evidence(beams, 0.8, free_margin, lower_beams, grid_faces=grid_faces):
            if time <= last_scan:
                raise ValueError("beam scans must have strictly increasing timestamps")
            last_scan = time
            if handoff_ns is not None and time > handoff_ns:
                break
            # Beam projection can use a pose up to MAX_SKEW_NS after the scan.
            # Keep that pose on the pre-handoff side of the timestamp as well.
            if handoff_ns is not None and time > handoff_ns - MAX_SKEW_NS:
                continue
            scans += 1
            last_used_scan = time
            history.update(free, hits)
            maps = {rule: history.classify(*rule) for rule in RULES}
            for rule, (mapped, _) in maps.items():
                ever_false[rule].update(mapped - reference)
            if time < next_check:
                continue
            next_check = time + 1_000_000_000
            index = bisect_left(times, time)
            closest = min(range(max(0, index - 1), min(len(times), index + 1)), key=lambda i: abs(times[i] - time))
            pose_time, position = trajectory[closest]
            radius = AIRFRAME_RADIUS_M + TRACKING_RESERVE_M
            envelope = swept_cells(position, position, radius)
            geometry_blocked += not envelope <= reference
            repeated = sum(history.returns[voxel] >= 2 for voxel in envelope & reference)
            repeated_free_returns += bool(repeated)
            for rule, (mapped, blocked) in maps.items():
                if abs(pose_time - time) > MAX_SKEW_NS:
                    outcome, path = "no_matching_pose", ()
                else:
                    outcome, path = plan(position, mapped, blocked, ROUTE_BUDGET_M, radius)
                counts[rule][outcome] += 1
                bound = clearance_bound(path, room, obstacles) if path else None
                if bound is not None:
                    bounds[rule] = min(bounds.get(rule, bound), bound)
                writer.writerow((time, *rule, *position, outcome, len(mapped & reference), len(mapped - reference),
                                 len(envelope - (mapped | blocked)), len(envelope & blocked), repeated,
                                 sum(dist(a, b) for a, b in pairwise(path)), bound))
                for i, point in enumerate(path):
                    routes.writerow((time, *rule, i, *point))
        if handoff_ns is not None and scans:
            if last_scan <= handoff_ns:
                raise ValueError("scan capture does not bracket the handoff")
            handoff_passed = write_handoff(output, handoff_ns, last_used_scan, trajectory, history, room, obstacles,
                                           reference, ever_false[(3, 3)], look_ahead=look_ahead)
    if not scans:
        raise ValueError("no qualifying scans")
    if handoff_ns is not None:
        print(f"Handoff check: {'passed' if handoff_passed else 'held'}")

    with (output / "summary.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(("free_confirmations", "minimum_free_scans", "scans", "checkpoints", "proposals", "start_blocked",
                         "final_free_observed", "reference_free", "ever_occupied_marked_free",
                         "ever_outside_marked_free", "checkpoints_with_repeated_returns_in_free_start_voxels",
                         "geometry_start_envelope_blocked", "min_geometry_bound_m"))
        for rule in RULES:
            mapped, _ = history.classify(*rule)
            outside = {cell for cell in ever_false[rule]
                       if any(not 0 <= i * CELL_SIZE_M < size for i, size in zip(cell, room, strict=True))}
            writer.writerow((*rule, scans, sum(counts[rule].values()), counts[rule]["route_proposed"],
                             counts[rule]["insufficient_start_clearance"], len(mapped & reference), len(reference),
                             len(ever_false[rule] - outside), len(outside), repeated_free_returns,
                             geometry_blocked, bounds.get(rule)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("beams", type=Path)
    parser.add_argument("poses", type=Path)
    parser.add_argument("--world", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--lower-beams", type=Path)
    parser.add_argument("--grid-faces", action="store_true", help="test return assignment for grid-aligned rooms")
    parser.add_argument("--free-margin", type=float, default=FREE_CELL_MARGIN_M,
                        help="require a free-space ray to cross this far inside a voxel face, in meters")
    parser.add_argument("--handoff-ms", type=int, help="score only scans at or before this simulation timestamp")
    parser.add_argument("--look-ahead", action="store_true", help="evaluate line-of-sight views at the handoff")
    args = parser.parse_args()
    if not 0 <= args.free_margin < CELL_SIZE_M / 2:
        parser.error("--free-margin must be between zero and half the voxel width")
    try:
        compare(args.beams, args.poses, args.world, args.output, args.lower_beams, grid_faces=args.grid_faces,
                free_margin=args.free_margin,
                handoff_ns=args.handoff_ms * 1_000_000 if args.handoff_ms is not None else None,
                look_ahead=args.look_ahead)
    except (OSError, KeyError, ValueError) as error:
        parser.exit(1, f"Conflict trial failed: {error}\n")
    print((args.output / "summary.csv").read_text(encoding="utf-8"), end="")


if __name__ == "__main__":
    main()
