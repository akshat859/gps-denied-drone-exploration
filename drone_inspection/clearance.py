"""Score sampled X500 centerline clearance against the Gazebo room geometry."""

import argparse
import csv
import json
import math
from itertools import pairwise
from pathlib import Path

from .multilevel import WORLD, Box, Point3, read_room
from .replay import MODEL, timestamp_ns

MIN_AIRBORNE_HEIGHT_M = 0.4
# Sphere centered at the PX4 v1.17 X500 Gazebo model origin. The swept propellers
# reach hypot(0.174, 0.174) + 0.140 m horizontally and sit at z=0.30 m
# (0.06 m above the base link, which is 0.24 m above the model origin).
# The landing skids and mounted LiDAR also fit inside this rounded bound.
AIRFRAME_RADIUS_M = 0.50


def obstacle_distance(point: Point3, box: Box) -> float:
    low, high = box
    return math.hypot(*(max(a - p, p - b, 0.0) for p, a, b in zip(point, low, high, strict=True)))


def read_trajectory(path: Path, *, complete_lines_only: bool = False) -> list[tuple[int, Point3]]:
    poses = {}
    with path.open(encoding="utf-8") as file:
        for line in file:
            if complete_lines_only and not line.endswith("\n"):
                break
            message = json.loads(line)
            for model in message["pose"]:
                if model.get("name") == MODEL:
                    position = model.get("position", {})
                    point = tuple(float(position.get(axis, 0)) for axis in "xyz")
                    if not all(map(math.isfinite, point)):
                        raise ValueError("nonfinite position in trajectory")
                    poses[timestamp_ns(message)] = point
    return sorted(poses.items())


def write_clearance(poses: list[tuple[int, Point3]], room: Point3, obstacles: tuple[Box, ...],
                    output: Path) -> dict:
    airborne = [(time, point) for time, point in poses if point[2] >= MIN_AIRBORNE_HEIGHT_M]
    if len(airborne) < 2:
        raise ValueError("trajectory has fewer than two airborne pose samples")
    start_time = airborne[0][0]
    walls, objects = [], []
    with (output / "trajectory.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(("time_s", "x_m", "y_m", "z_m", "wall_clearance_m", "obstacle_clearance_m",
                         "airframe_wall_bound_m", "airframe_obstacle_bound_m", "airframe_ceiling_bound_m"))
        for time, (x, y, z) in airborne:
            wall = min(x, room[0] - x, y, room[1] - y)
            obstacle = min(obstacle_distance((x, y, z), box) for box in obstacles)
            writer.writerow(((time - start_time) / 1e9, x, y, z, wall, obstacle,
                             wall - AIRFRAME_RADIUS_M, obstacle - AIRFRAME_RADIUS_M,
                             room[2] - z - AIRFRAME_RADIUS_M))
            walls.append(wall)
            objects.append(obstacle)
    ceiling = room[2] - max(p[2] for _, p in airborne)
    return {
        "airborne_samples": len(airborne),
        "airborne_duration_s": (airborne[-1][0] - start_time) / 1e9,
        "path_length_m": sum(math.dist(a, b) for (_, a), (_, b) in pairwise(airborne)),
        "max_pose_gap_s": max((b - a) / 1e9 for (a, _), (b, _) in pairwise(airborne)),
        "min_wall_clearance_m": min(walls),
        "min_obstacle_clearance_m": min(objects),
        "min_ceiling_clearance_m": ceiling,
        "airframe_radius_m": AIRFRAME_RADIUS_M,
        "min_airframe_wall_bound_m": min(walls) - AIRFRAME_RADIUS_M,
        "min_airframe_obstacle_bound_m": min(objects) - AIRFRAME_RADIUS_M,
        "min_airframe_ceiling_bound_m": ceiling - AIRFRAME_RADIUS_M,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("poses", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--world", type=Path, default=WORLD, help="room SDF used for scoring")
    args = parser.parse_args()
    try:
        args.output.mkdir(parents=True, exist_ok=True)
        room, obstacles = read_room(args.world)
        result = write_clearance(read_trajectory(args.poses), room, obstacles, args.output)
        (args.output / "clearance.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    except (OSError, KeyError, ValueError) as error:
        parser.exit(1, f"Clearance scoring failed: {error}\n")
    print(f"Sampled centerline clearance: {result['min_wall_clearance_m']:.3f} m to walls, "
          f"{result['min_obstacle_clearance_m']:.3f} m to obstacles, "
          f"{result['min_ceiling_clearance_m']:.3f} m to ceiling.")
    print(f"Sampled full-airframe clearance lower bound: {result['min_airframe_wall_bound_m']:.3f} m to walls, "
          f"{result['min_airframe_obstacle_bound_m']:.3f} m to obstacles, "
          f"{result['min_airframe_ceiling_bound_m']:.3f} m to ceiling.")


if __name__ == "__main__":
    main()
