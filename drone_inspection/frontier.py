"""Compare nearest-frontier exploration with the Stage 1 scripted survey."""

import argparse
import csv
import math
from collections import deque
from dataclasses import dataclass
from itertools import pairwise
from pathlib import Path

from .stage1 import (
    CELL_SIZE_M, ROUTE, WALLS, Beam, Cell, Coverage, Point, Pose,
    cell_at, direction, endpoint, reference_floor, scan, write_report, write_scan_log,
)

def neighbors(cell: Cell) -> tuple[Cell, ...]:
    x, y = cell
    return (x + 1, y), (x, y + 1), (x - 1, y), (x, y - 1)


def center(cell: Cell) -> Point:
    x, y = cell
    return (x + 0.5) * CELL_SIZE_M, (y + 0.5) * CELL_SIZE_M


def wall_cells(pose: Pose, beams: tuple[Beam, ...]) -> set[Cell]:
    """Mark the cell immediately past each hit on the grid-aligned wall."""
    occupied = set()
    for beam in beams:
        if beam.hit:
            x, y = endpoint(pose, beam)
            dx, dy = direction(pose.yaw_deg, beam.bearing_deg)
            occupied.add(cell_at((x + dx * 1e-7, y + dy * 1e-7)))
    return occupied


def box_distance(start: Point, end: Point, low: Point, high: Point) -> float:
    """Distance from an axis-aligned leg to a box, which may be a wall segment."""
    return math.hypot(*(
        max(0.0, c - max(a, b), min(a, b) - d)
        for a, b, c, d in zip(start, end, low, high)
    ))


def frontier_path(
    start: Cell, free: set[Cell], occupied: set[Cell], scanned: set[Cell], max_steps: int,
) -> tuple[Cell, ...]:
    """Find the shortest reachable path to an unscanned cell one step back from a frontier."""
    traversable = free - occupied
    # Require all edge neighbors to be free. For axis-aligned center-to-center
    # motion, the closest remaining cell can only approach at a diagonal corner.
    clear = {cell for cell in traversable if all(n in traversable for n in neighbors(cell))}
    if start not in clear:
        return ()
    known = free | occupied
    frontiers = {cell for cell in traversable if any(n not in known for n in neighbors(cell))}
    parents: dict[Cell, Cell] = {}
    seen = {start}
    queue = deque([(start, 0)])
    while queue:
        cell, steps = queue.popleft()
        if cell != start and cell not in scanned and any(n in frontiers for n in neighbors(cell)):
            path = [cell]
            while path[-1] != start:
                path.append(parents[path[-1]])
            return tuple(reversed(path))
        if steps == max_steps:
            continue
        for neighbor in neighbors(cell):
            if neighbor not in clear or neighbor in seen:
                continue
            seen.add(neighbor)
            parents[neighbor] = cell
            queue.append((neighbor, steps + 1))
    return ()


@dataclass(frozen=True)
class Stop:
    pose: Pose
    beams: tuple[Beam, ...]
    path: tuple[Point, ...]
    distance_m: float
    observed_cells: int


def explore(scan_limit: int, distance_limit_m: float) -> tuple[list[Stop], Coverage]:
    pose = ROUTE[0]
    start = cell_at(pose.position)
    coverage = Coverage()
    occupied: set[Cell] = set()
    scanned: set[Cell] = set()
    stops = []
    path = (pose.position,)
    distance_m = 0.0
    coverage.record_motion(pose.position, pose.position)

    for _ in range(scan_limit):
        for previous, current in pairwise(path):
            coverage.record_motion(previous, current)
        beams = scan(pose)
        coverage.record_scan(pose, beams)
        occupied.update(wall_cells(pose, beams))
        scanned.add(start)
        stops.append(Stop(pose, beams, path, distance_m, len(coverage.observations)))
        if len(stops) == scan_limit:
            break

        remaining_steps = math.floor((distance_limit_m - distance_m) / CELL_SIZE_M)
        cells = frontier_path(start, set(coverage.observations), occupied, scanned, remaining_steps)
        if not cells:
            break
        start = cells[-1]
        path = tuple(center(cell) for cell in cells)
        distance_m += (len(cells) - 1) * CELL_SIZE_M
        pose = Pose(*path[-1], pose.yaw_deg)

    return stops, coverage


def path_distance(path: tuple[Point, ...]) -> float:
    return sum(math.dist(start, end) for start, end in pairwise(path))


def wall_clearance(path: tuple[Point, ...]) -> float:
    """Score minimum centerline clearance between axis-aligned legs and reference walls."""
    wall_boxes = [(tuple(map(min, start, end)), tuple(map(max, start, end))) for start, end in WALLS]
    return min(
        box_distance(start, end, low, high)
        for start, end in pairwise((path[0], *path))
        for low, high in wall_boxes
    )


def write_decision_log(path: Path, stops: list[Stop]) -> None:
    with path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(("scan_index", "x_m", "y_m", "total_distance_m", "mapped_cells", "path_xy_m"))
        for index, stop in enumerate(stops):
            waypoints = " | ".join(f"{x:.2f} {y:.2f}" for x, y in stop.path)
            writer.writerow((index, *stop.pose.position, stop.distance_m, stop.observed_cells, waypoints))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("output/frontier"))
    args = parser.parse_args()

    scripted_path = tuple(pose.position for pose in ROUTE)
    scan_limit = len(ROUTE)
    distance_limit = path_distance(scripted_path)
    stops, coverage = explore(scan_limit, distance_limit)
    flight_path = (stops[0].pose.position, *(point for stop in stops for point in stop.path[1:]))

    floor = reference_floor()
    scripted = Coverage()
    for pose in ROUTE:
        scripted.record_scan(pose, scan(pose))
    print(f"Limits: {scan_limit} scans, {distance_limit:g} m")
    for name, result, count, route in (
        ("Scripted", scripted, scan_limit, scripted_path),
        ("Frontier", coverage, len(stops), flight_path),
    ):
        observed = floor & result.observations.keys()
        repeated = sum(result.observations[cell] > 1 for cell in observed)
        false = len(result.observations.keys() - floor)
        print(f"{name}: {len(observed)}/{len(floor)} cells ({len(observed) / len(floor):.1%}), "
              f"{count} scans, {path_distance(route):g} m, {repeated} repeated cells, "
              f"{false} false observations, {wall_clearance(route):.3f} m minimum wall clearance")
    if len(stops) < scan_limit:
        print("Frontier stop: no reachable unscanned vantage point within the remaining distance.")

    args.output.mkdir(parents=True, exist_ok=True)
    poses = tuple(stop.pose for stop in stops)
    scans = tuple(stop.beams for stop in stops)
    first_observed = Coverage().record_scan(poses[0], scans[0])
    write_report(args.output / "report.svg", scans[0], first_observed, coverage, floor,
                 scan_poses=poses, flight_path=flight_path, title="Frontier exploration")
    write_scan_log(args.output / "scans.csv", scans, poses)
    write_decision_log(args.output / "decisions.csv", stops)
    print(f"Wrote report.svg, scans.csv, and decisions.csv to {args.output.resolve()}")


if __name__ == "__main__":
    main()
