"""Accumulate free-space and return evidence from recorded world-frame LiDAR rays."""

import argparse
import csv
import math
from collections import Counter
from heapq import merge
from itertools import groupby, product
from pathlib import Path

from .multilevel import WORLD, Point3, Voxel, free_voxels, read_room
from .stage1 import CELL_SIZE_M, grid_cells_along

SURFACE_INSET_M = 0.02
FREE_CELL_MARGIN_M = 0.05
FACE_TOLERANCE_M = 0.03


def crosses_interior(start: Point3, delta: Point3, voxel: Voxel, margin: float) -> bool:
    """Clip the ray to the inner box and require a positive-length intersection."""
    entry, exit = 0.0, 1.0
    for origin, step, index in zip(start, delta, voxel, strict=True):
        low = index * CELL_SIZE_M + margin
        high = (index + 1) * CELL_SIZE_M - margin
        if step == 0:
            if not low < origin < high:
                return False
            continue
        first, last = sorted(((low - origin) / step, (high - origin) / step))
        entry, exit = max(entry, first), min(exit, last)
        if exit - entry <= 1e-12:
            return False
    return True


def ray_evidence(start: Point3, end: Point3, hit: bool,
                 free_margin: float = FREE_CELL_MARGIN_M,
                 grid_faces: bool = False, *, face_axis: int | None = None,
                 surface_patch: tuple[int, Voxel] | None = None,
                 free_range_m: float | None = None) -> tuple[set[Voxel], Voxel | None]:
    delta = tuple(b - a for a, b in zip(start, end, strict=True))
    occupied = None
    free_end = end
    if hit:
        distance = math.dist(start, end)
        if distance == 0:
            raise ValueError("a LiDAR return must have a positive range")
        fraction = SURFACE_INSET_M / distance
        # Sample slightly past the return so a grid-aligned surface is assigned to its back side.
        occupied = tuple(math.floor((b + fraction * step) / CELL_SIZE_M) for b, step in zip(end, delta))
        if grid_faces:
            # Leave a range uncertainty band without extending free evidence past the measurement.
            free_fraction = 1 - FACE_TOLERANCE_M / distance
            faces = [(axis, round(value / CELL_SIZE_M)) for axis, value in enumerate(end)
                     if abs(value - round(value / CELL_SIZE_M) * CELL_SIZE_M) <= FACE_TOLERANCE_M
                     and abs(delta[axis]) / distance >= 0.2]
            # A supported surface normal can disambiguate nearby grid faces.
            if surface_patch is not None:
                axis, occupied = surface_patch
                face = (occupied[axis] + (delta[axis] < 0)) * CELL_SIZE_M
                free_fraction = min(free_fraction, (face - start[axis]) / delta[axis])
            elif len(faces) > 1 and face_axis is not None:
                faces = [face for face in faces if face[0] == face_axis]
            if surface_patch is None and len(faces) == 1:
                axis, index = faces[0]
                occupied = tuple(index - int(delta[i] < 0) if i == axis else math.floor(value / CELL_SIZE_M)
                                 for i, value in enumerate(end))
                free_fraction = min(free_fraction, (index * CELL_SIZE_M - start[axis]) / delta[axis])
            free_end = tuple(a + max(0.0, free_fraction) * step for a, step in zip(start, delta))
    if free_range_m is not None:
        distance = math.hypot(*delta)
        limit = min(1.0, max(0.0, free_range_m) / distance) if distance else 0.0
        if math.dist(start, free_end) > limit * distance:
            free_end = tuple(a + limit * step for a, step in zip(start, delta))
    free_delta = tuple(b - a for a, b in zip(start, free_end))
    free = {(x, y, z) for x, y, z in grid_cells_along(start, free_end)
            if not free_margin or crosses_interior(start, free_delta, (x, y, z), free_margin)}
    free.discard(occupied)
    return free, occupied


def scan_evidence(beams: Path, min_sensor_height: float = 0.0,
                  free_margin: float = FREE_CELL_MARGIN_M, *, grid_faces: bool = False, observe_return=None):
    """Yield one set of free and return evidence per timestamped scan."""
    with beams.open(encoding="utf-8", newline="") as file:
        for timestamp, rows in groupby(csv.DictReader(file), lambda row: row["scan_time_ns"]):
            free, hits = set(), set()
            used = False
            for row in rows:
                start = tuple(float(row[f"sensor_{axis}_m"]) for axis in "xyz")
                if start[2] < min_sensor_height:
                    break
                hit = row["hit"] == "1"
                end = tuple(float(row[f"endpoint_{axis}_m"]) for axis in "xyz")
                axis = row.get("surface_axis")
                patch = row.get("surface_patch")
                if patch:
                    patch_axis, i, j, k = map(int, patch.split("/"))
                    patch = patch_axis, (i, j, k)
                if hit and grid_faces and patch and row.get("surface_only") == "1":
                    crossed, occupied = set(), patch[1]
                else:
                    limit = row.get("free_range_m")
                    crossed, occupied = ray_evidence(start, end, hit, free_margin, grid_faces,
                                                     face_axis=int(axis) if axis else None, surface_patch=patch or None,
                                                     free_range_m=float(limit) if limit else None)
                    if hit and grid_faces and row.get("grazing_candidate"):
                        crossed.clear()
                used = True
                free.update(crossed)
                if occupied is not None:
                    hits.add(occupied)
                    if observe_return is not None:
                        observe_return(row, occupied)
            if used:
                yield int(timestamp), free - hits, hits


def accumulate(beams: Path, min_sensor_height: float = 0.0,
               free_margin: float = FREE_CELL_MARGIN_M,
               lower_beams: Path | None = None) -> tuple[Counter[Voxel], Counter[Voxel], int]:
    free_counts: Counter[Voxel] = Counter()
    hit_counts: Counter[Voxel] = Counter()
    scans = 0
    for _, free, hits in combined_evidence(beams, min_sensor_height, free_margin, lower_beams):
        free_counts.update(free)
        hit_counts.update(hits)
        scans += 1
    if not scans:
        raise ValueError("beam log has no scans")
    return free_counts, hit_counts, scans


def combined_evidence(beams: Path, min_sensor_height: float, free_margin: float = FREE_CELL_MARGIN_M,
                      lower_beams: Path | None = None, *, grid_faces: bool = False):
    """Pair both viewpoints at shared airborne timestamps, retaining conflicting returns."""
    upper = scan_evidence(beams, min_sensor_height, free_margin, grid_faces=grid_faces)
    if lower_beams is None:
        yield from upper
        return
    lower = scan_evidence(lower_beams, 0.0, free_margin, grid_faces=grid_faces)
    # The sensors share a 5 Hz clock. The upper capture defines the common flight window.
    ordered = merge(((time, 0, free, hits) for time, free, hits in upper),
                    ((time, 1, free, hits) for time, free, hits in lower), key=lambda row: row[0])
    for time, scans in groupby(ordered, key=lambda row: row[0]):
        views = {view: (free, hits) for _, view, free, hits in scans}
        if 0 in views:
            upper_free, upper_hits = views[0]
            lower_free, lower_hits = views.get(1, (set(), set()))
            hits = upper_hits | lower_hits
            yield time, (upper_free | lower_free) - hits, hits


def write_map(output: Path, room: Point3, free: set[Voxel], hits: set[Voxel], *,
              traversed: set[Voxel] | None = None) -> None:
    columns, rows, layers = (round(length / CELL_SIZE_M) for length in room)
    scale = 10
    elements = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="720" height="484" viewBox="0 0 720 484">',
        '<title>Recorded LiDAR coverage by altitude</title>',
        '<rect width="100%" height="100%" fill="white"/>',
        '<g font-family="Arial,sans-serif" fill="#172437">',
        '<text x="24" y="38" font-size="23" font-weight="bold">Recorded LiDAR coverage by altitude</text>',
    ]
    colors = {"Unknown": "#e5e7eb", "Observed free": "#479f90", "LiDAR return": "#485669"}
    for layer in range(layers):
        left, top = 24 + (layer % 3) * 238, 82 + (layer // 3) * 196
        label = f"{layer * CELL_SIZE_M:.1f}–{(layer + 1) * CELL_SIZE_M:.1f} m"
        elements.append(f'<text x="{left}" y="{top - 10}" font-size="14">{label}</text>')
        for x, y in product(range(columns), range(rows)):
            voxel = (x, y, layer)
            status = "LiDAR return" if voxel in hits else "Observed free" if voxel in free else "Unknown"
            px, py = left + x * scale, top + (rows - y - 1) * scale
            elements.append(f'<rect x="{px}" y="{py}" width="{scale}" height="{scale}" '
                            f'fill="{colors[status]}" stroke="white" stroke-width="0.5"/>')
            if traversed is not None and voxel in traversed:
                elements.append(f'<circle cx="{px + scale / 2:g}" cy="{py + scale / 2:g}" r="2.5" fill="#c54b24"/>')
    for left, (label, color) in zip((24, 150, 312), colors.items()):
        elements.append(f'<rect x="{left}" y="457" width="14" height="14" fill="{color}"/>')
        elements.append(f'<text x="{left + 21}" y="469" font-size="13">{label}</text>')
    if traversed is not None:
        elements.append('<circle cx="482" cy="464" r="4" fill="#c54b24"/>')
        elements.append('<text x="497" y="469" font-size="13">Traversed by vehicle center</text>')
    elements.append('</g></svg>')
    output.write_text("\n".join(elements) + "\n", encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("beams", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--lower-beams", type=Path)
    parser.add_argument("--world", type=Path, default=WORLD, help="room SDF used for scoring")
    parser.add_argument("--min-sensor-height", type=float, default=0.0,
                        help="skip scans below this height in meters")
    parser.add_argument("--free-margin", type=float, default=FREE_CELL_MARGIN_M,
                        help="require free-space rays to cross the voxel interior inset by this distance (meters)")
    args = parser.parse_args()
    if not 0 <= args.free_margin < CELL_SIZE_M / 2:
        parser.error("--free-margin must be nonnegative and less than half a voxel")
    try:
        free_counts, hit_counts, scans = accumulate(args.beams, args.min_sensor_height, args.free_margin,
                                                   args.lower_beams)
        room, obstacles = read_room(args.world)
        reference = free_voxels(room, obstacles)
        room_cells = set(product(*(range(round(length / CELL_SIZE_M)) for length in room)))
        hits = set(hit_counts)
        free = set(free_counts) - hits
        observed = len(reference & free)
        args.output.mkdir(parents=True, exist_ok=True)
        with (args.output / "voxels.csv").open("w", encoding="utf-8", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(("x_index", "y_index", "z_index", "free_scans", "hit_scans", "status"))
            for voxel in sorted(free_counts.keys() | hits):
                writer.writerow((*voxel, free_counts[voxel], hit_counts[voxel],
                                 "hit" if voxel in hits else "free"))
        write_map(args.output / "coverage.svg", room, free, hits)
    except (OSError, KeyError, ValueError) as error:
        parser.exit(1, f"Coverage failed: {error}\n")
    metrics = (scans, observed, len(reference), len((free & room_cells) - reference),
               len(free - room_cells), len(reference & hits))
    with (args.output / "coverage_summary.csv").open("w", encoding="utf-8", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(("scans", "observed_free_voxels", "reference_free_voxels", "occupied_marked_free",
                         "outside_marked_free", "free_with_return"))
        writer.writerow(metrics)
    print(f"{scans} scans: {observed}/{len(reference)} reference free voxels observed ({observed / len(reference):.1%}).")
    print(f"{metrics[3]} occupied room voxels marked free, {metrics[4]} free voxels outside room bounds, "
          f"{metrics[5]} reference free voxels with a return.")


if __name__ == "__main__":
    main()
