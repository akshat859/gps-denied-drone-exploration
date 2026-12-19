"""Experimental 121-column inspection LiDAR calibration for the map worker."""
import math

from drone_inspection import gps_free_map, lidar_views, replay
from drone_inspection.voxel_coverage import FACE_TOLERANCE_M

original_ray = replay.ogre2_pixel_ray


def pixel_ray(direction, size):
    x, y, z = direction
    # Both ends of the closed ring sample the same depth pixel. The sign
    # of sin(pi) otherwise sends the last column to the adjacent pixel.
    if size == 128 and abs(x + .5) < 1e-12 and abs(y) < 1e-12 and abs(abs(z)-math.sqrt(.75)) < 1e-12:
        direction = x, 0., z
    return original_ray(direction, size)


def seam_wall(points, row, *, endpoint=None):
    """Require duplicate agreement and a continuous three-beam wall segment."""
    ends = [points.get((row, col)) for col in (-60, 60)]
    if None in ends or math.dist(*ends) > .005:
        return None
    checked = ends if endpoint is None else (points[row, endpoint],)
    if any(abs(math.remainder(p[2], .5)) > FACE_TOLERANCE_M for p in checked):
        return None
    candidates = set()
    for sign in (-1, 1):
        side = [points.get((row, sign * col)) for col in (59, 58, 57)]
        if None in side:
            continue
        for axis, tangent in ((0, 1), (1, 0)):
            values = [p[axis] for p in ends + side]
            if max(values)-min(values) > .006 or any(abs(math.remainder(v,.5)) > FACE_TOLERANCE_M for v in values):
                continue
            links = [(a,b) for a,b in zip([ends[0], *side],side)]
            if endpoint is not None:
                links.append((ends[1],side[0]))
            steps = [b[tangent]-a[tangent] for a,b in links]
            if all(math.dist(a,b) <= .20 for a,b in links) and (min(steps) >= .025 or max(steps) <= -.025):
                candidates.add(axis)
    return next(iter(candidates)) if len(candidates) == 1 else None


def install():
    base = gps_free_map.surface_axes

    def axes(points):
        normals = dict(base(points))
        for row in (-4, 4):
            keys = ((row, -60), (row, 60))
            for key in keys:
                axis = seam_wall(points, row, endpoint=key[1])
                if axis is not None and all(normals.get(k, axis) == axis for k in keys):
                    normals[key] = axis
        yield from normals.items()

    replay.ogre2_pixel_ray = lidar_views.ogre2_pixel_ray = pixel_ray
    gps_free_map.surface_axes = axes
