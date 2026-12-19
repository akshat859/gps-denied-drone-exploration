"""Run a fixed-altitude LiDAR and coverage experiment in a known floor plan."""

import argparse
import csv
import math
from dataclasses import dataclass, field
from itertools import pairwise
from pathlib import Path


Point = tuple[float, float]
Cell = tuple[int, int]
Wall = tuple[Point, Point]

CELL_SIZE_M = 0.5
ALTITUDE_M = 1.0
MAX_RANGE_M = 5.0
BEAM_COUNT = 180
FLOOR_OUTLINE = (
    (1, 1), (13, 1), (13, 4), (8, 4), (8, 6),
    (12, 6), (12, 9), (5, 9), (5, 4), (1, 4),
)
WALLS = tuple(pairwise((*FLOOR_OUTLINE, FLOOR_OUTLINE[0])))


@dataclass(frozen=True)
class Pose:
    x_m: float
    y_m: float
    yaw_deg: float

    @property
    def position(self) -> Point:
        return self.x_m, self.y_m


@dataclass(frozen=True)
class Beam:
    bearing_deg: float
    distance_m: float
    hit: bool


ROUTE = (
    Pose(2.25, 2.25, 90),
    Pose(6.25, 2.25, 90),
    Pose(6.25, 7.25, 0),
    Pose(10.25, 7.25, 180),
    Pose(6.25, 7.25, 0),
    Pose(6.25, 2.25, 90),
)


def direction(yaw_deg: float, bearing_deg: float) -> Point:
    angle = math.radians(yaw_deg + bearing_deg)
    return math.cos(angle), math.sin(angle)


def scan(pose: Pose, walls: tuple[Wall, ...] = WALLS) -> tuple[Beam, ...]:
    """Return the first wall intersection along each beam, up to max range."""
    beams = []
    for index in range(BEAM_COUNT):
        bearing_deg = index * 360 / BEAM_COUNT
        dx, dy = direction(pose.yaw_deg, bearing_deg)
        closest = MAX_RANGE_M
        hit = False
        for (x1, y1), (x2, y2) in walls:
            if x1 == x2 and abs(dx) > 1e-12:
                distance = (x1 - pose.x_m) / dx
                crossing = pose.y_m + distance * dy
                on_wall = min(y1, y2) - 1e-12 <= crossing <= max(y1, y2) + 1e-12
            elif y1 == y2 and abs(dy) > 1e-12:
                distance = (y1 - pose.y_m) / dy
                crossing = pose.x_m + distance * dx
                on_wall = min(x1, x2) - 1e-12 <= crossing <= max(x1, x2) + 1e-12
            else:
                continue
            if on_wall and 0 <= distance <= closest:
                closest = distance
                hit = True
        beams.append(Beam(bearing_deg, closest, hit))
    return tuple(beams)


def endpoint(pose: Pose, beam: Beam) -> Point:
    dx, dy = direction(pose.yaw_deg, beam.bearing_deg)
    return pose.x_m + dx * beam.distance_m, pose.y_m + dy * beam.distance_m


def cell_at(point: Point) -> Cell:
    x, y = point
    return math.floor(x / CELL_SIZE_M), math.floor(y / CELL_SIZE_M)


def grid_cells_along(start: tuple[float, ...], end: tuple[float, ...]) -> set[tuple[int, ...]]:
    """Collect grid cells crossed for a positive length, in two or three dimensions."""
    if start == end:
        return set()
    crossings = [0.0, 1.0]
    for first, last in zip(start, end):
        low, high = sorted((first, last))
        for boundary in range(math.floor(low / CELL_SIZE_M) + 1, math.ceil(high / CELL_SIZE_M)):
            crossings.append((boundary * CELL_SIZE_M - first) / (last - first))

    delta = tuple(last - first for first, last in zip(start, end, strict=True))
    cells = set()
    for first, last in pairwise(sorted(crossings)):
        if last - first > 1e-12:
            middle = (first + last) / 2
            cells.add(tuple(math.floor((value + middle * step) / CELL_SIZE_M)
                            for value, step in zip(start, delta)))
    return cells


def cells_along(start: Point, end: Point) -> set[Cell]:
    return {(x, y) for x, y in grid_cells_along(start, end)}


@dataclass
class Coverage:
    traveled: set[Cell] = field(default_factory=set)
    observations: dict[Cell, int] = field(default_factory=dict)

    def record_motion(self, start: Point, end: Point) -> None:
        self.traveled.update(cells_along(start, end))
        self.traveled.add(cell_at(end))

    def record_scan(self, pose: Pose, beams: tuple[Beam, ...]) -> set[Cell]:
        observed = set()
        for beam in beams:
            if beam.distance_m > 0:
                observed.update(cells_along(pose.position, endpoint(pose, beam)))
        for cell in observed:
            self.observations[cell] = self.observations.get(cell, 0) + 1
        return observed


def reference_floor() -> set[Cell]:
    """Score against the modeled floor using an inside-polygon test at cell centers."""
    columns, rows = zip(*(cell_at(point) for point in FLOOR_OUTLINE))
    floor = set()
    for row in range(min(rows), max(rows)):
        for column in range(min(columns), max(columns)):
            x = (column + 0.5) * CELL_SIZE_M
            y = (row + 0.5) * CELL_SIZE_M
            east_crossings = sum(
                x1 == x2 and x < x1 and min(y1, y2) < y < max(y1, y2)
                for (x1, y1), (x2, y2) in WALLS
            )
            if east_crossings % 2:
                floor.add((column, row))
    return floor


def write_report(
    path: Path, first_scan: tuple[Beam, ...], first_observed: set[Cell],
    coverage: Coverage, floor: set[Cell], *, scan_poses: tuple[Pose, ...] = ROUTE,
    flight_path: tuple[Point, ...] = tuple(pose.position for pose in ROUTE),
    title: str = "Indoor LiDAR coverage",
) -> None:
    """Draw the reference walls, first scan, and accumulated coverage to scale."""
    colors = {
        "unknown": "#e5e7eb", "observed": "#a9ded2", "repeated": "#52b3a0",
        "traveled": "#a678dc", "wall": "#26344a", "beam": "#05786c", "pose": "#6b28ae",
    }
    pixels_per_m = 40
    scale = CELL_SIZE_M * pixels_per_m
    elements = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="1076" height="514" '
        'viewBox="0 0 1076 514" role="img" aria-labelledby="title desc">',
        '<title id="title">Stage 1 indoor LiDAR experiment</title>',
        '<desc id="desc">The left panel shows the initial scan. The right panel '
        'shows accumulated coverage along the route through the branched floor plan.</desc>',
        '<rect width="1076" height="514" fill="white"/>',
        '<g font-family="Arial, sans-serif" fill="#172437">',
    ]

    def line(start: Point, end: Point, color: str, width: float, opacity: float = 1) -> str:
        x1, y1 = start
        x2, y2 = end
        return (f'<line x1="{x1:.2f}" y1="{y1:.2f}" x2="{x2:.2f}" y2="{y2:.2f}" '
                f'stroke="{color}" stroke-width="{width}" opacity="{opacity}"/>')

    def draw_label(x: int, y: int, label: str, size: int, weight: int = 400) -> None:
        elements.append(f'<text x="{x}" y="{y}" font-size="{size}" font-weight="{weight}">{label}</text>')

    draw_label(28, 38, title, 25, 650)
    for panel, left in enumerate((28, 568)):
        def project(point: Point) -> Point:
            x, y = point
            return left + (x - 1) * pixels_per_m, 444 - (y - 1) * pixels_per_m

        draw_label(left, 75, ("First scan", f"Coverage after {len(scan_poses)} scans")[panel], 17, 600)
        observed_count = len(floor & (first_observed if panel == 0 else coverage.observations.keys()))
        draw_label(left, 98, f"{observed_count} of {len(floor)} floor cells observed", 13)
        for column, row in sorted(floor):
            cell = (column, row)
            count = int(cell in first_observed) if panel == 0 else coverage.observations.get(cell, 0)
            color = colors[("unknown", "observed", "repeated")[min(count, 2)]]
            x, y = project((column * CELL_SIZE_M, (row + 1) * CELL_SIZE_M))
            elements.append(f'<rect x="{x}" y="{y}" width="{scale}" height="{scale}" '
                            f'fill="{color}" stroke="white" stroke-width="0.65"/>')
            if panel == 1 and cell in coverage.traveled:
                elements.append(f'<circle cx="{x + scale / 2}" cy="{y + scale / 2}" '
                                f'r="6" fill="none" stroke="{colors["traveled"]}" stroke-width="1.5"/>')

        if panel == 0:
            pose = scan_poses[0]
            for beam in first_scan:
                elements.append(line(project(pose.position), project(endpoint(pose, beam)), colors["beam"], 0.85, 0.25))
            dx, dy = direction(pose.yaw_deg, 0)
            heading = (pose.x_m + 0.4 * dx, pose.y_m + 0.4 * dy)
            elements.append(line(project(pose.position), project(heading), colors["pose"], 2.5))
        else:
            for previous, current in pairwise(flight_path):
                elements.append(line(project(previous), project(current), colors["pose"], 2))
        for start, end in WALLS:
            elements.append(line(project(start), project(end), colors["wall"], 2.5))
        poses = scan_poses[:1] if panel == 0 else scan_poses
        for pose in dict.fromkeys(poses):
            x, y = project(pose.position)
            elements.append(f'<circle cx="{x}" cy="{y}" r="4.5" fill="{colors["pose"]}" stroke="white"/>')

    for left, (name, label) in zip((28, 182, 372), (
        ("unknown", "Unknown"), ("observed", "Observed once"), ("repeated", "Observed on multiple scans"),
    )):
        elements.append(f'<rect x="{left}" y="475" width="16" height="16" fill="{colors[name]}"/>')
        draw_label(left + 24, 488, label, 13)
    elements.append(f'<circle cx="652" cy="483" r="6" fill="none" stroke="{colors["traveled"]}" stroke-width="1.5"/>')
    draw_label(668, 488, "Traveled cell", 13)
    elements.append(line((848, 483), (928, 483), colors["wall"], 2))
    draw_label(940, 488, "2 m", 13)
    elements.append("</g></svg>")
    path.write_text("\n".join(elements) + "\n", encoding="utf-8")


def write_scan_log(path: Path, scans: tuple[tuple[Beam, ...], ...], poses: tuple[Pose, ...] = ROUTE) -> None:
    with path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow((
            "scan_index", "x_m", "y_m", "z_m", "yaw_deg", "bearing_deg",
            "range_m", "hit", "endpoint_x_m", "endpoint_y_m",
        ))
        for index, (pose, beams) in enumerate(zip(poses, scans, strict=True)):
            for beam in beams:
                x, y = endpoint(pose, beam)
                writer.writerow((
                    index, pose.x_m, pose.y_m, ALTITUDE_M, pose.yaw_deg,
                    beam.bearing_deg, f"{beam.distance_m:.6f}", int(beam.hit),
                    f"{x:.6f}", f"{y:.6f}",
                ))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("output"))
    args = parser.parse_args()

    scans = tuple(scan(pose) for pose in ROUTE)
    coverage = Coverage()
    first_observed = coverage.record_scan(ROUTE[0], scans[0])
    coverage.record_motion(ROUTE[0].position, ROUTE[0].position)
    for (previous, pose), beams in zip(pairwise(ROUTE), scans[1:], strict=True):
        coverage.record_motion(previous.position, pose.position)
        coverage.record_scan(pose, beams)

    floor = reference_floor()
    observed = floor & coverage.observations.keys()
    repeated = sum(coverage.observations[cell] > 1 for cell in observed)
    false_observations = len(coverage.observations.keys() - floor)
    print(f"Observed floor: {len(observed)}/{len(floor)} cells ({len(observed) / len(floor):.1%})")
    print(f"Unknown floor: {len(floor - observed)} cells")
    print(f"Observed on multiple scans: {repeated} cells")
    print(f"Traveled: {len(coverage.traveled)} cells")
    print(f"False observed cells: {false_observations}")

    args.output.mkdir(parents=True, exist_ok=True)
    write_scan_log(args.output / "scans.csv", scans)
    write_report(args.output / "report.svg", scans[0], first_observed, coverage, floor)
    print(f"Wrote scans.csv and report.svg to {args.output.resolve()}")


if __name__ == "__main__":
    main()
