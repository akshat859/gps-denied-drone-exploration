"""Offline wall-normal candidate for ambiguous returns near a mapped floor."""
import math

from drone_inspection import gps_free_map
from drone_inspection.stage1 import CELL_SIZE_M
from drone_inspection.voxel_coverage import FACE_TOLERANCE_M


def junction_axis(points, key):
    """Require a continuous wall run ending between two measured floor rays."""
    row, col = key
    point = points[key]
    if row >= 0 or not 0 < point[2] <= FACE_TOLERANCE_M:
        return None
    below = points.get((row - 1, col))
    if below is None or abs(below[2]) > .005:
        return None
    axes = [i for i in (0, 1) if abs(math.remainder(point[i], CELL_SIZE_M)) <= FACE_TOLERANCE_M]
    if len(axes) != 1:
        return None
    axis = axes[0]
    tangent = 1 - axis
    for sign in (-1, 1):
        floor = points.get((row, col - sign))
        if floor is None or abs(floor[2]) > .005 or math.dist(point, floor) > .2:
            continue
        wall = [points.get((row, col + sign*i)) for i in (1, 2, 3)]
        if None in wall or min(p[2] for p in wall) <= FACE_TOLERANCE_M:
            continue
        if any(abs(p[axis] - point[axis]) > .006 for p in wall):
            continue
        pairs = list(zip([point, *wall], wall))
        steps = [b[tangent] - a[tangent] for a, b in pairs]
        if (all(math.dist(a, b) <= .20 and b[2] > a[2] for a, b in pairs)
                and (min(steps) >= .025 or max(steps) <= -.025)
                and (floor[tangent] - point[tangent]) * steps[0] < 0):
            return axis
    return None


def supported_wall(start, point, counts, axis):
    """Both exact face tiles must have independent same-side scan support."""
    if axis not in (0, 1):
        return None
    faces = {face[0]: face for face, _ in gps_free_map.nearby_faces(
        start, point, (axis, 2), neighboring_tiles=True, minimum_incidence=.2)}
    if len(faces) != 2 or faces[2][1] != -1:
        return None
    if any(counts.get(face, 0) < gps_free_map.RANGE_AWARE_MIN_SCANS for face in faces.values()):
        return None
    return faces[axis]


def install():
    """Scope the candidate to a single sequential replay or map worker."""
    original_axes = gps_free_map.surface_axes
    original_match = gps_free_map.nearby_supported_plane
    candidates = {}

    def axes(points):
        candidates.clear()
        normals = dict(original_axes(points))
        for key, point in points.items():
            if key not in normals and 0 < point[2] <= FACE_TOLERANCE_M:
                axis = junction_axis(points, key)
                if axis is not None:
                    candidates[point] = axis
        yield from normals.items()

    def match(start, endpoint, counts, normal=None, *, neighboring_tiles=False):
        result = original_match(start, endpoint, counts, normal, neighboring_tiles=neighboring_tiles)
        if result is not None or normal is not None or not neighboring_tiles:
            return result
        return supported_wall(start, endpoint, counts, candidates.get(endpoint))

    gps_free_map.surface_axes = axes
    gps_free_map.nearby_supported_plane = match
