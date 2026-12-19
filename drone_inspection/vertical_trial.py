"""Compare horizontal and multi-elevation LiDAR on the same recorded flight."""

import argparse
import csv
import math
from collections import Counter
from itertools import pairwise
from pathlib import Path

from .clearance import AIRFRAME_RADIUS_M
from .frontier import box_distance
from .frontier_3d import plan
from .multilevel import Box, Point3, free_voxels, read_room
from .replay import LIDAR_OFFSET, MODEL, read_messages, rotate, timestamp_ns
from .self_returns import ray_interval
from .voxel_coverage import ray_evidence

ELEVATIONS = (-75, -60, -45, -30, -15, 0, 15, 30, 45, 60, 75)
AZIMUTHS = range(-135, 136, 3)
SCAN_INTERVAL_NS = 200_000_000
CHECK_INTERVAL_NS = 1_000_000_000
MAX_RANGE_M = 30.0
MIN_RANGE_M = 0.10
MIN_SENSOR_HEIGHT_M = 0.80
ROUTE_BUDGET_M = 3.0
TRACKING_RESERVE_M = 0.15


def first_return(origin: Point3, direction: Point3, room: Point3, obstacles: tuple[Box, ...]) -> float:
    shell = ray_interval(origin, direction, ((0, 0, 0), room))
    if shell is None or not shell[0] <= 0 < shell[1]:
        raise ValueError("sensor origin is outside the modeled room")
    distance = shell[1]
    for obstacle in obstacles:
        interval = ray_interval(origin, direction, obstacle)
        if interval is not None and interval[1] > 0:
            distance = min(distance, max(0.0, interval[0]))
    return distance


def scan_rays(origin: Point3, attitude: dict, room: Point3, obstacles: tuple[Box, ...]):
    for elevation in ELEVATIONS:
        pitch = math.radians(elevation)
        for azimuth in AZIMUTHS:
            yaw = math.radians(azimuth)
            direction = rotate((math.cos(pitch) * math.cos(yaw), math.cos(pitch) * math.sin(yaw),
                                math.sin(pitch)), attitude)
            distance = first_return(origin, direction, room, obstacles)
            if distance < MIN_RANGE_M:
                continue
            endpoint = tuple(p + min(distance, MAX_RANGE_M) * d for p, d in zip(origin, direction, strict=True))
            yield elevation, ray_evidence(origin, endpoint, distance < MAX_RANGE_M)


def clearance_bound(path: tuple[Point3, ...], room: Point3, obstacles: tuple[Box, ...]) -> float:
    shell = min(min(value, size - value) for point in path for value, size in zip(point, room, strict=True))
    nearest = min((box_distance(a, b, low, high) for a, b in pairwise(path) for low, high in obstacles),
                  default=math.inf)
    return min(shell, nearest) - AIRFRAME_RADIUS_M


def compare(poses: Path, world: Path, output: Path) -> list[tuple]:
    room, obstacles = read_room(world)
    reference = free_voxels(room, obstacles)
    maps = {name: (set(), set()) for name in ("horizontal", "multi_elevation")}
    outcomes = {name: Counter() for name in maps}
    bounds = {name: [] for name in maps}
    reserve_proposals = Counter()
    output.mkdir(parents=True, exist_ok=True)
    next_scan = next_check = scans = 0
    with (output / "checkpoints.csv").open("w", newline="", encoding="utf-8") as file, \
         (output / "proposals.csv").open("w", newline="", encoding="utf-8") as path_file:
        writer = csv.writer(file)
        waypoints = csv.writer(path_file)
        writer.writerow(("time_ns", "sensor", "outcome", "known_free_voxels", "route_m", "geometry_bound_m",
                         "with_15cm_reserve"))
        waypoints.writerow(("time_ns", "sensor", "reserve_m", "waypoint_index", "x_m", "y_m", "z_m"))
        for message in read_messages(poses):
            time = timestamp_ns(message)
            if time < next_scan:
                continue
            model = next((model for model in message["pose"] if model.get("name") == MODEL), None)
            if model is None:
                continue
            position = tuple(float(model.get("position", {}).get(axis, 0)) for axis in "xyz")
            attitude = model["orientation"]
            origin = tuple(p + offset for p, offset in zip(position, rotate(LIDAR_OFFSET, attitude), strict=True))
            if origin[2] < MIN_SENSOR_HEIGHT_M:
                continue
            next_scan = time + SCAN_INTERVAL_NS
            scans += 1
            horizontal_free, horizontal_hits = set(), set()
            multi_free, multi_hits = set(), set()
            for elevation, (crossed, hit) in scan_rays(origin, attitude, room, obstacles):
                multi_free.update(crossed)
                if hit is not None:
                    multi_hits.add(hit)
                if elevation == 0:
                    horizontal_free.update(crossed)
                    if hit is not None:
                        horizontal_hits.add(hit)
            for name, new_free, new_hits in (("horizontal", horizontal_free, horizontal_hits),
                                              ("multi_elevation", multi_free, multi_hits)):
                free, hits = maps[name]
                free.update(new_free - new_hits)
                hits.update(new_hits)
                if time >= next_check:
                    outcome, path = plan(position, free, hits, ROUTE_BUDGET_M)
                    reserve_outcome, reserve_path = plan(position, free, hits, ROUTE_BUDGET_M,
                                                         AIRFRAME_RADIUS_M + TRACKING_RESERVE_M)
                    outcomes[name][outcome] += 1
                    reserve_proposals[name] += bool(reserve_path)
                    bound = clearance_bound(path, room, obstacles) if path else None
                    if bound is not None:
                        bounds[name].append(bound)
                    writer.writerow((time, name, outcome, len(free - hits),
                                     sum(math.dist(a, b) for a, b in pairwise(path)), bound, reserve_outcome))
                    for reserve, proposed in ((0, path), (TRACKING_RESERVE_M, reserve_path)):
                        for index, point in enumerate(proposed):
                            waypoints.writerow((time, name, reserve, index, *point))
            if time >= next_check:
                next_check = time + CHECK_INTERVAL_NS
    if not scans:
        raise ValueError("no recorded poses at the required LiDAR height")

    rows = []
    for name, (free, hits) in maps.items():
        observed = free - hits
        rows.append((name, scans, sum(outcomes[name].values()), outcomes[name]["route_proposed"],
                     outcomes[name]["insufficient_start_clearance"], len(reference & observed), len(reference),
                     len(observed - reference), min(bounds[name], default=None), reserve_proposals[name]))
    with (output / "summary.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(("sensor", "scan_poses", "checkpoints", "proposals", "start_blocked", "free_observed",
                         "reference_free", "false_free", "min_proposal_geometry_bound_m", "proposals_with_15cm_reserve"))
        writer.writerows(rows)
    return rows


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("poses", type=Path)
    parser.add_argument("--world", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    for name, scans, checks, proposals, blocked, observed, total, false, bound, reserved in compare(
            args.poses, args.world, args.output):
        clearance = f", minimum proposal clearance bound {bound:.3f} m" if bound is not None else ""
        print(f"{name}: {observed}/{total} free voxels ({observed / total:.1%}), {false} false free, "
              f"{proposals}/{checks} proposals, {reserved}/{checks} with 15 cm reserve, "
              f"{blocked} start-blocked, {scans} scan poses{clearance}")


if __name__ == "__main__":
    main()
