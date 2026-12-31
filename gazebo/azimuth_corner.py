"""Opt-in inspection LiDAR azimuth calibration and measured corner matching."""
import math

from drone_inspection import gps_free_map, lidar_views, replay
from drone_inspection.stage1 import CELL_SIZE_M
from gazebo import rear_seam


def pixel_ray(direction, size):
    """Keep cardinal bearings on the same depth pixel from either side of zero."""
    if size == 128:
        x, y, z = direction
        direction = (0. if abs(x) < 1e-14 else x, 0. if abs(y) < 1e-14 else y, z)
    return rear_seam.pixel_ray(direction, size)


def calibrated_ray(direction, size):
    """Apply both corrections. The nominally level row is a pixel boundary too."""
    x, y, z = direction
    if size == 128 and abs(z) < 1e-14:
        z = 0.
    return pixel_ray((x, y, z), size)


def corner_face(start, endpoint, counts):
    """Resolve a short return before two independently measured crossing planes."""
    candidates = []
    for face, _ in gps_free_map.nearby_faces(start, endpoint, range(3),
                                              neighboring_tiles=True, minimum_incidence=.2):
        axis, side, cell = face
        if counts.get(face, 0) < gps_free_map.RANGE_AWARE_MIN_SCANS:
            continue
        plane = (cell[axis] + (side < 0)) * CELL_SIZE_M
        fraction = (plane - start[axis]) / (endpoint[axis] - start[axis])
        if fraction >= 1:
            candidates.append((fraction, face))
    if len(candidates) < 2:
        return None
    # Only the first intersection is observable. A neighboring tile on the
    # plane is insufficient. Never extend free evidence to the intersection.
    fraction, face = min(candidates)
    axis, _, cell = face
    if all(i == axis or math.floor((a + fraction*(b-a))/CELL_SIZE_M) == cell[i]
           for i, (a, b) in enumerate(zip(start, endpoint))):
        return face
    return None


def install():
    replay.ogre2_pixel_ray = lidar_views.ogre2_pixel_ray = calibrated_ray
    previous = gps_free_map.nearby_supported_plane

    def match(start, endpoint, counts, normal=None, *, neighboring_tiles=False):
        result = previous(start, endpoint, counts, normal, neighboring_tiles=neighboring_tiles)
        if result is not None or normal is not None or not neighboring_tiles:
            return result
        return corner_face(start, endpoint, counts)

    gps_free_map.nearby_supported_plane = match
