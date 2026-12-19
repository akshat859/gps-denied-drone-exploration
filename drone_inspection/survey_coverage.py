"""Measure complementary coverage of registered GPS-free survey maps."""

import argparse
import csv
import json
from pathlib import Path

from .multilevel import free_voxels, read_room
from .stage1 import CELL_SIZE_M
from .voxel_coverage import write_map


def compare(west, east, world, output, east_boundary, *, additional=()):
    room, obstacles = read_room(world)
    reference = free_voxels(room, obstacles)
    sector = {cell for cell in reference if cell[0] * CELL_SIZE_M >= east_boundary}
    folders = (west, east, *additional)
    surveyed = []
    for folder in folders:
        summary = json.loads((folder / "report.json").read_text(encoding="utf-8"))
        checkpoint = next(item for item in summary["maps"] if item["pose_source"] == "lidar_grid")["checkpoints"][-1]
        if (not summary.get("source_flight_passed") or checkpoint["occupied_ever_marked_free"]
                or checkpoint["outside_ever_marked_free"]):
            raise ValueError(f"{folder} needs a completed flight with zero transient false-free voxels")
        with (folder / "lidar_grid" / "voxels.csv").open(newline="", encoding="utf-8") as file:
            free = {tuple(int(row[key]) for key in ("east_index", "north_index", "height_index"))
                    for row in csv.DictReader(file) if row["classification"] == "free"}
        if free - reference or len(free) != checkpoint["confirmed_reference_free"]:
            raise ValueError(f"{folder} voxel classifications differ from its scored checkpoint")
        surveyed.append(free)
    west_free, east_free, *_ = surveyed
    combined = set().union(*surveyed)
    missing = reference - combined
    report = dict(reference_free=len(reference), west_flight_confirmed=len(west_free),
                  east_flight_confirmed=len(east_free), overlap=len(west_free & east_free),
                  newly_confirmed_by_east=len(east_free - west_free), combined_confirmed=len(combined),
                  combined_coverage_fraction=len(combined) / len(reference),
                  combined_volume_m3=len(combined) * CELL_SIZE_M ** 3,
                  east_sector_reference_free=len(sector), east_sector_before=len(west_free & sector),
                  east_sector_combined=len(combined & sector),
                  remaining_by_height=[sum(cell[2] == layer for cell in missing)
                                       for layer in range(round(room[2] / CELL_SIZE_M))],
                  input_maps=[str(folder) for folder in folders])
    if additional:
        report["newly_confirmed_by_additional_flights"] = len(combined - (west_free | east_free))
        report["individual_confirmed_voxels"] = [len(free) for free in surveyed]
    output.mkdir(parents=True, exist_ok=True)
    (output / "report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    with (output / "confirmed_voxels.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(("east_index", "north_index", "height_index", "west_flight", "east_flight",
                         *(f"additional_flight_{i}" for i in range(1, len(additional) + 1))))
        writer.writerows((*cell, *(int(cell in free) for free in surveyed)) for cell in sorted(combined))
    write_map(output / "coverage.svg", room, combined, set())
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("west", type=Path)
    parser.add_argument("east", type=Path)
    parser.add_argument("--world", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--east-sector-start", type=float, default=6.5)
    parser.add_argument("--additional", type=Path, action="append", default=[],
                        help="include another completed survey on the same room grid")
    args = parser.parse_args()
    compare(args.west, args.east, args.world, args.output, args.east_sector_start, additional=args.additional)
