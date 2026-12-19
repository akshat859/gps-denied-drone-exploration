"""Predict views using the calibrated rays of the simulated inspection LiDAR."""

import math
import csv
from collections import deque
from itertools import groupby

from .multilevel import Point3, Voxel
from .replay import LIDAR_OFFSET, ogre2_pixel_ray, on_cube_face_boundary
from .self_returns import ray_interval
from .stage1 import CELL_SIZE_M, grid_cells_along
from .voxel_coverage import FACE_TOLERANCE_M


def recent_ray_channels(beams, accepted, *, scan_count=3):
    """Return channels present in any of the last three accepted filtered scans.

    Missing rays cannot support a promised view. This consumes the same projected
    measurements as mapping, after self-return and seam filtering; it neither
    restores discarded rays nor creates occupancy/free-space evidence.
    """
    if scan_count < 1:
        raise ValueError("scan_count must be positive")
    recent = deque(maxlen=scan_count)
    with beams.open(encoding="utf-8", newline="") as stream:
        for stamp, rows in groupby(csv.DictReader(stream), lambda r: int(r["scan_time_ns"])):
            if stamp in accepted:
                recent.append({(round(float(r["elevation_deg"]) / 15),
                                round((float(r["bearing_deg"]) + 180) / 3) % 120) for r in rows})
    return set().union(*recent) if len(recent) == scan_count else None


class SampledLidarView:
    """Model a level hover at the current heading with the 121 by 11 sensor."""

    def __init__(self, heading_rad: float, interior_margin_m: float, *, available_channels=None):
        self.heading = heading_rad
        self.cos_heading = math.cos(heading_rad)
        self.sin_heading = math.sin(heading_rad)
        self.margin = interior_margin_m
        self.available_channels = (None if available_channels is None else
                                   frozenset((row, column % 120) for row, column in available_channels))
        self.rays = {}

    def direction(self, row, column):
        key = row, column % 120
        if self.available_channels is not None and key not in self.available_channels:
            return None
        if key not in self.rays:
            pitch = math.radians(row * 15)
            bearing = math.radians(key[1] * 3 - 180)
            nominal = (math.cos(pitch) * math.cos(bearing),
                       math.cos(pitch) * math.sin(bearing), math.sin(pitch))
            calibrated = None
            if not on_cube_face_boundary(nominal):
                x, y, z = ogre2_pixel_ray(nominal, 128)
                calibrated = (x * self.cos_heading - y * self.sin_heading,
                              x * self.sin_heading + y * self.cos_heading, z)
            self.rays[key] = calibrated
        return self.rays[key]

    def visible(self, position: Point3, targets: set[Voxel], free: set[Voxel],
                range_m: float, sensor_height_m: float, *, guard_depth_edges=False) -> set[Voxel]:
        origin = (position[0] + LIDAR_OFFSET[0] * self.cos_heading,
                  position[1] + LIDAR_OFFSET[0] * self.sin_heading,
                  position[2] + sensor_height_m)
        visible = set()
        for cell in targets:
            center = tuple((i + 0.5) * CELL_SIZE_M for i in cell)
            dx, dy, dz = (p - o for p, o in zip(center, origin, strict=True))
            if math.hypot(dx, dy, dz) > range_m + math.sqrt(3) * CELL_SIZE_M / 2:
                continue
            bearing = math.degrees(math.atan2(dy, dx) - self.heading)
            column = round((bearing + 180) / 3) % 120
            row = round(math.degrees(math.atan2(dz, math.hypot(dx, dy))) / 15)
            bounds = (tuple(i * CELL_SIZE_M + self.margin for i in cell),
                      tuple((i + 1) * CELL_SIZE_M - self.margin for i in cell))
            if self.cell_visible(origin, cell, bounds, free, range_m, row, column,
                                 guard_depth_edges=guard_depth_edges):
                visible.add(cell)
        return visible

    def verification_visible(self, position, targets, free, range_m, sensor_height_m):
        """Prefer rays with known clear adjacent bearings for conflict verification."""
        return self.visible(position, targets, free, range_m, sensor_height_m, guard_depth_edges=True)

    def cell_visible(self, origin, cell, bounds, free, range_m, row, column, *, guard_depth_edges=False):
        # Nearby rows and bearings account for the finite width of a voxel.
        for elevation in range(max(-5, row - 1), min(5, row + 1) + 1):
            for bearing in range(column - 2, column + 3):
                direction = self.direction(elevation, bearing)
                if direction is None:
                    continue
                interval = ray_interval(origin, direction, bounds)
                if interval is None or interval[1] <= 0 or max(0, interval[0]) >= range_m:
                    continue
                distance = (max(0, interval[0]) + min(range_m, interval[1])) / 2
                endpoint = tuple(o + distance * d for o, d in zip(origin, direction, strict=True))
                if not grid_cells_along(origin, endpoint) - {cell} <= free:
                    continue
                if guard_depth_edges:
                    adjacent_clear = True
                    for neighbor in (bearing - 1, bearing + 1):
                        adjacent = self.direction(elevation, neighbor)
                        if adjacent is None:
                            continue
                        endpoint = tuple(o + (distance + FACE_TOLERANCE_M) * d
                                         for o, d in zip(origin, adjacent, strict=True))
                        if not grid_cells_along(origin, endpoint) - {cell} <= free:
                            adjacent_clear = False
                            break
                    if not adjacent_clear:
                        continue
                return True
        return False
