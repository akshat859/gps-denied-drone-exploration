"""Run the recorded handoff with equivalent native ray geometry in the worker only."""
import importlib.util
import math
from pathlib import Path
import runpy
import sys

from drone_inspection import gps_free_map, lidar_odometry, voxel_coverage


def load_geometry(path):
    spec = importlib.util.spec_from_file_location('_fast_mapping_geometry', path)
    native = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(native)
    return native


def install_geometry(native):
    reference = voxel_coverage.grid_cells_along

    def grid_cells(start, end):
        result = native.grid_cells(start, end)
        return reference(start, end) if result is NotImplemented else result

    if voxel_coverage.CELL_SIZE_M != .5:
        raise RuntimeError('Native geometry requires the half-meter grid')
    voxel_coverage.grid_cells_along = grid_cells
    voxel_coverage.crosses_interior = native.crosses_interior


def surface_axes(points):
    """Find supported patches without constructing temporary vectors or sorting axes."""
    for (elevation, bearing), (x, y, z) in points.items():
        for bearing_offset in (-1, 1):
            side = points.get((elevation, bearing + bearing_offset))
            if side is None:
                continue
            ux, uy, uz = side[0] - x, side[1] - y, side[2] - z
            for elevation_offset in (-1, 1):
                above = points.get((elevation + elevation_offset, bearing))
                if above is None:
                    continue
                vx, vy, vz = above[0] - x, above[1] - y, above[2] - z
                nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
                ax, ay, az = abs(nx), abs(ny), abs(nz)
                area = math.hypot(nx, ny, nz)
                if area <= .001:
                    continue
                if ax >= ay and ax >= az:
                    axis, normal, edge = 0, ax, max(abs(ux), abs(vx))
                elif ay >= az:
                    axis, normal, edge = 1, ay, max(abs(uy), abs(vy))
                else:
                    axis, normal, edge = 2, az, max(abs(uz), abs(vz))
                if normal > .995 * area and edge < .015:
                    yield (elevation, bearing), axis
                    break
            else:
                continue
            break


if __name__ == '__main__':
    library = Path(sys.argv.pop(1)).resolve(strict=True)
    install_geometry(load_geometry(library))
    lidar_odometry.surface_axes = surface_axes
    gps_free_map.surface_axes = surface_axes
    runpy.run_module('drone_inspection.registered_handoff', run_name='__main__')
