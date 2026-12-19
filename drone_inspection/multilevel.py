"""Compare fixed-height and variable-height horizontal scans in a 3D room."""

import argparse
import csv
import math
from itertools import pairwise, product
from pathlib import Path
from xml.etree import ElementTree

from .stage1 import CELL_SIZE_M, Coverage, Point, Pose, Wall, scan

Voxel = tuple[int, int, int]
Point3 = tuple[float, float, float]
Box = tuple[Point3, Point3]
WORLD = Path(__file__).resolve().parents[1] / "gazebo/worlds/multilevel_inspection.sdf"
SCAN_POINTS = ((1.25, 1.25), (8.75, 1.25), (8.75, 6.75), (1.25, 6.75))
FIXED_HEIGHTS = (0.75,) * 12
VARIABLE_HEIGHTS = (0.75,) * 4 + (1.75,) * 4 + (2.25,) * 4


def read_room(world: Path = WORLD) -> tuple[Point3, tuple[Box, ...]]:
    """Read the authored world's axis-aligned box dimensions and poses."""
    model = ElementTree.parse(world).find("world/model[@name='room']")
    shell = model.find("link[@name='shell']")
    floor = shell.find("collision[@name='floor']")
    ceiling = shell.find("collision[@name='ceiling']")
    width, length, _ = map(float, floor.findtext("geometry/box/size").split())
    ceiling_z = float(ceiling.findtext("pose").split()[2])
    ceiling_thickness = float(ceiling.findtext("geometry/box/size").split()[2])
    room_size = (width, length, ceiling_z - ceiling_thickness / 2)
    obstacles = []
    for element in model.findall("link[@name='obstacles']/collision"):
        position = tuple(map(float, element.findtext("pose").split()[:3]))
        size = tuple(map(float, element.findtext("geometry/box/size").split()))
        low = tuple(p - s / 2 for p, s in zip(position, size, strict=True))
        high = tuple(p + s / 2 for p, s in zip(position, size, strict=True))
        obstacles.append((low, high))
    return room_size, tuple(obstacles)


def rectangle_walls(low: Point, high: Point) -> tuple[Wall, ...]:
    x1, y1 = low
    x2, y2 = high
    return tuple(pairwise((low, (x2, y1), high, (x1, y2), low)))


def section_walls(z: float, room: Point3, obstacles: tuple[Box, ...]) -> tuple[Wall, ...]:
    return rectangle_walls((0, 0), room[:2]) + tuple(
        wall for low, high in obstacles if low[2] <= z < high[2]
        for wall in rectangle_walls(low[:2], high[:2])
    )


def free_voxels(room: Point3, obstacles: tuple[Box, ...]) -> set[Voxel]:
    free = set()
    for voxel in product(*(range(round(length / CELL_SIZE_M)) for length in room)):
        point = tuple((index + 0.5) * CELL_SIZE_M for index in voxel)
        if not any(all(a <= value < b for a, value, b in zip(low, point, high)) for low, high in obstacles):
            free.add(voxel)
    return free


def survey(
    heights: tuple[float, ...], room: Point3, obstacles: tuple[Box, ...],
) -> tuple[tuple[Point3, ...], dict[Voxel, int]]:
    """Record scan evidence in the altitude bin containing each horizontal scan."""
    path = tuple((*SCAN_POINTS[i % len(SCAN_POINTS)], z) for i, z in enumerate(heights))
    layers: dict[int, Coverage] = {}
    for x, y, z in path:
        layer = math.floor(z / CELL_SIZE_M)
        if layer not in layers:
            layers[layer] = Coverage()
        pose = Pose(x, y, 0)
        layers[layer].record_scan(pose, scan(pose, section_walls(z, room, obstacles)))
    observations = {(x, y, layer): count for layer, coverage in layers.items()
                    for (x, y), count in coverage.observations.items()}
    return path, observations


def route_legs(stops: tuple[Point3, ...]) -> tuple[Point3, ...]:
    """Insert the vertical move at the previous scan position before each new layer."""
    path = [stops[0]]
    for start, end in pairwise(stops):
        if start[2] != end[2]:
            path.append((*start[:2], end[2]))
        path.append(end)
    return tuple(path)


def write_report(path: Path, free: set[Voxel], fixed: dict[Voxel, int], variable: dict[Voxel, int]) -> None:
    """Show both scan strategies at each flown altitude."""
    layers = sorted({layer for _, _, layer in fixed.keys() | variable.keys()})
    columns = 1 + max(x for x, _, _ in free)
    rows = 1 + max(y for _, y, _ in free)
    scale = 8
    row_height = rows * scale + 12
    legend_y = 82 + len(layers) * row_height + 10
    height = legend_y + 16
    width = 612
    colors = {"unknown": "#e5e7eb", "observed": "#479f90", "obstacle": "#485669"}
    elements = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}" width="{width}" height="{height}">',
        '<title>LiDAR coverage by altitude</title>',
        '<rect width="100%" height="100%" fill="white"/>',
        '<g font-family="Arial,sans-serif" fill="#172437">',
        '<text x="24" y="34" font-size="23" font-weight="bold">LiDAR coverage by altitude</text>',
        '<text x="116" y="64" font-size="16">Fixed height</text>',
        '<text x="373" y="64" font-size="16">Variable height</text>',
    ]
    for row, layer in enumerate(layers):
        top = 82 + row * row_height
        altitude = (layer + 0.5) * CELL_SIZE_M
        elements.append(f'<text x="24" y="{top + 20}" font-size="14">{altitude:.2f} m</text>')
        for left, observations in ((116, fixed), (373, variable)):
            for x, y in product(range(columns), range(rows)):
                voxel = (x, y, layer)
                key = "obstacle" if voxel not in free else "observed" if voxel in observations else "unknown"
                px, py = left + x * scale, top + (rows - y - 1) * scale
                elements.append(f'<rect x="{px}" y="{py}" width="{scale}" height="{scale}" '
                                f'fill="{colors[key]}" stroke="white" stroke-width="0.5"/>')
    for left, key in ((116, "unknown"), (236, "observed"), (366, "obstacle")):
        elements.append(f'<rect x="{left}" y="{legend_y - 11}" width="13" height="13" fill="{colors[key]}"/>')
        elements.append(f'<text x="{left + 19}" y="{legend_y}" font-size="13">{key.capitalize()}</text>')
    elements.append('</g></svg>')
    path.write_text("\n".join(elements) + "\n", encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("output/multilevel"))
    args = parser.parse_args()
    room, obstacles = read_room()
    free = free_voxels(room, obstacles)
    args.output.mkdir(parents=True, exist_ok=True)
    reports = []
    with (args.output / "summary.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(("run", "scans", "route_m", "observed_free_voxels", "free_voxels", "false_free_voxels"))
        for name, heights in (("Fixed height", FIXED_HEIGHTS), ("Variable height", VARIABLE_HEIGHTS)):
            path, observed = survey(heights, room, obstacles)
            count = len(free & observed.keys())
            false = len(observed.keys() - free)
            distance = sum(math.dist(start, end) for start, end in pairwise(route_legs(path)))
            writer.writerow((name, len(path), distance, count, len(free), false))
            print(f"{name}: {count}/{len(free)} free voxels ({count / len(free):.1%}), "
                  f"{len(path)} scans, {distance:g} m, {false} false free voxels")
            reports.append(observed)
    write_report(args.output / "report.svg", free, *reports)


if __name__ == "__main__":
    main()
