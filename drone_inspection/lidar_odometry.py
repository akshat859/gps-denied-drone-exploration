"""Estimate room-relative position from live multi-elevation scans and IMU attitude."""

import math

from .known_wall import scan_channels
from .lidar_heading import MAX_HEADING_CORRECTION_AGE_NS, PlaneTracker, match_planes, plane_centers, wall_heading
from .px4_pose_trial import px4_orientation
from .replay import LIDAR_OFFSET, ogre2_face_size, ogre2_pixel_ray, on_cube_face_boundary, rotate
from .self_returns import self_return

def surface_axes(points):
    """Yield the axis of each supported planar patch in an angular scan grid."""
    for (elevation, bearing), center in points.items():
        for b in (-1, 1):
            side = points.get((elevation, bearing + b))
            if side is None:
                continue
            u = tuple(x - o for x, o in zip(side, center, strict=True))
            for e in (-1, 1):
                above = points.get((elevation + e, bearing))
                if above is None:
                    continue
                v = tuple(x - o for x, o in zip(above, center, strict=True))
                normal = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
                axis = max(range(3), key=lambda i: abs(normal[i]))
                area = math.hypot(*normal)
                if area > 0.001 and abs(normal[axis]) > 0.995 * area and max(abs(u[axis]), abs(v[axis])) < 0.015:
                    yield (elevation, bearing), axis
                    break
            else:
                continue
            break


def surface_coordinates(rows):
    """Collect coordinates from planar patches with axis-aligned normals."""
    points = {(round(row["elevation_deg"] / 15), round(row["bearing_deg"] / 3)):
              tuple(row[f"endpoint_{axis}_m"] for axis in "xyz") for row in rows}
    evidence = [[], [], []]
    for key, axis in surface_axes(points):
        evidence[axis].append(points[key][axis])
    return evidence


class LidarOdometry:
    """Match walls for horizontal position and track a ceiling plane for height."""

    def __init__(self):
        self.horizontal = PlaneTracker(extend_reference=False)
        self.ceiling = None
        self.anchor_ns = None
        self.height = 0.0
        self.height_stamp = None
        self.rays = {}
        self.last_heading = None
        self.pending_planes = ({}, {})

    def learn_visible_planes(self, stamp, planes):
        """Keep alternate wall references observed repeatedly alongside a known wall."""
        for axis, (current, reference, pending) in enumerate(
                zip(planes, self.horizontal.references, self.pending_planes, strict=True)):
            position = self.horizontal.position[axis]
            if (self.horizontal.fix_times[axis] != stamp
                    or match_planes(reference[:1], current, position, 0.03) is None):
                pending.clear()
                continue
            observed = {}
            for local in current:
                world = local + position
                if any(abs(value - world) < 0.12 for value in reference):
                    continue
                match = min(pending, key=lambda previous: abs(previous - world), default=math.inf)
                count = pending[match] + 1 if abs(match - world) <= 0.03 else 1
                if count >= 3:
                    reference.append(world)
                else:
                    observed[world] = count
            pending.clear()
            pending.update(observed)

    def update(self, stamp, scan, attitude_ned, *, allow_recent_heading=False, learn_wall_references=False):
        if scan.get("frame") != "link" or int(scan.get("verticalCount", 1)) <= 1:
            raise ValueError("expected the X500 multi-elevation LiDAR in the link frame")
        q = px4_orientation(attitude_ned)
        norm = math.hypot(*q)
        orientation = dict(zip("wxyz", (v / norm for v in q), strict=True))
        offset = rotate(LIDAR_OFFSET, orientation)
        face_size = ogre2_face_size(scan)
        rows = []
        for pitch, beam in scan_channels(scan):
            if not beam.hit:
                continue
            key = pitch, beam.bearing_deg, face_size
            if key not in self.rays:
                bearing = math.radians(beam.bearing_deg)
                ray = (math.cos(pitch) * math.cos(bearing), math.cos(pitch) * math.sin(bearing), math.sin(pitch))
                self.rays[key] = None if on_cube_face_boundary(ray) else ogre2_pixel_ray(ray, face_size)
            ray = self.rays[key]
            if ray is None or self_return(LIDAR_OFFSET, ray, beam.distance_m):
                continue
            endpoint = tuple(o + beam.distance_m * r for o, r in zip(offset, rotate(ray, orientation), strict=True))
            rows.append(dict(elevation_deg=math.degrees(pitch), bearing_deg=beam.bearing_deg, hit="1",
                             **dict(zip(("endpoint_x_m", "endpoint_y_m", "endpoint_z_m"), endpoint, strict=True))))

        correction = wall_heading(rows)
        if correction is None:
            if not allow_recent_heading or self.last_heading is None:
                return None
            last_stamp, correction = self.last_heading
            if not 0 < stamp - last_stamp <= MAX_HEADING_CORRECTION_AGE_NS:
                return None
            fresh = wall_heading(rows, prior=correction)
            if fresh is not None:
                correction = fresh
                self.last_heading = stamp, correction
        else:
            self.last_heading = stamp, correction
        c, s = math.cos(correction), math.sin(correction)
        for row in rows:
            x, y = row["endpoint_x_m"], row["endpoint_y_m"]
            row["endpoint_x_m"], row["endpoint_y_m"] = c * x - s * y, s * x + c * y
        east, north, up = (plane_centers(values) for values in surface_coordinates(rows))
        ceiling = max(up, default=0.0)
        if ceiling < 0.5:
            return None
        if self.anchor_ns is None:
            if not east or not north:
                return None
            # The hover starts in a corner facing nearby walls. Distant
            # surfaces can enter or leave view as the flight altitude changes.
            east, north = ([min(values, key=abs)] for values in (east, north))
            self.ceiling = ceiling
            self.anchor_ns = stamp
        height = self.ceiling - ceiling
        if self.height_stamp is not None:
            dt = (stamp - self.height_stamp) / 1e9
            if dt <= 0 or abs(self.height - height) > min(0.45, 0.08 + 0.65 * dt):
                return None
        xy = self.horizontal.update(stamp, (east, north), (0.0, 0.0))
        if xy is None:
            return None
        if learn_wall_references:
            self.learn_visible_planes(stamp, (east, north))
        self.height, self.height_stamp = height, stamp
        return *xy, height
