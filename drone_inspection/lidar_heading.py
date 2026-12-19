"""Estimate heading and translation corrections from flat indoor LiDAR returns."""

import csv
import math
from itertools import chain, groupby, pairwise
from statistics import median

from .conflict_trial import MAX_HANDOFF_SCAN_AGE_NS
from .pose_error_trial import drifted_point
from .stage1 import CELL_SIZE_M

MAX_HEADING_CORRECTION_AGE_NS = 1_250_000_000


def grid_translation(rows):
    """Estimate translation from repeated returns on locally flat voxel faces."""
    shifts = []
    for values in flat_returns(rows):
        residuals = [r for v in values if abs(r := math.remainder(v, CELL_SIZE_M)) <= .12]
        shifts.append(-median(residuals) if len(residuals) >= 25 else 0.0)
    return tuple(shifts)


def flat_returns(rows):
    """Collect coordinates along axes supported by neighbors in both scan directions."""
    points = {(round(float(row["elevation_deg"]) / 15), round(float(row["bearing_deg"]) / 3)):
              tuple(float(row[f"endpoint_{axis}_m"]) for axis in "xyz")
              for row in rows if row["hit"] == "1"}
    evidence = [[], [], []]
    for (elevation, bearing), center in points.items():
        horizontal = [points[key] for key in ((elevation, bearing-1), (elevation, bearing+1)) if key in points]
        vertical = [points[key] for key in ((elevation-1, bearing), (elevation+1, bearing)) if key in points]
        for axis, value in enumerate(center):
            if (any(abs(p[axis] - value) < .015 for p in horizontal)
                    and any(abs(p[axis] - value) < .015 for p in vertical)):
                evidence[axis].append(value)
    return evidence


def plane_centers(values):
    """Represent each supported planar patch once, independent of point count."""
    ordered = sorted(values)
    boundaries = [0, *(i for i in range(1, len(ordered)) if ordered[i] - ordered[i-1] > .04), len(ordered)]
    return [median(ordered[a:b]) for a, b in pairwise(boundaries)
            if b - a >= 8 and ordered[b-1] - ordered[a] <= .10]


def match_planes(reference, current, prior, limit):
    """Infer an axis position by matching surfaces to earlier observed planes."""
    if not reference or not current:
        return None
    candidates = {old - new for old in reference for new in current if abs(old - new - prior) <= limit}
    ranks = []
    for candidate in candidates:
        nearest = [(min(reference, key=lambda old: abs(old - new - candidate)), new) for new in current]
        matches = [(old, new) for old, new in nearest if abs(old - new - candidate) <= .07]
        # One observed plane must not cast multiple votes for the same surface.
        count = len({old for old, _ in matches})
        estimate = median([old - new for old, new in matches])
        ranks.append((count, estimate))
    if not ranks:
        return None
    count, estimate = max(ranks, key=lambda match: (match[0], -abs(match[1] - prior), -match[1]))
    if any(n == count and abs(other - estimate) > .18 for n, other in ranks):
        return None
    return estimate


class PlaneTracker:
    def __init__(self, *, extend_reference=True):
        self.position = None
        self.references = ([], [])
        self.fix_times = [0, 0]
        self.extend_reference = extend_reference

    def update(self, time, planes, initial_xy):
        # The existing low-speed trial commands 0.25 m/s. The search window
        # allows 0.35 m/s plus 8 cm for measurement and pose error, with a cap
        # for reacquisition after the survey turns.
        initializing = self.position is None
        if initializing:
            if not all(planes):
                return None
            self.position = list(initial_xy)
            self.fix_times[:] = [time, time]
        else:
            for axis, current in enumerate(planes):
                dt = (time - self.fix_times[axis]) / 1e9
                estimate = match_planes(self.references[axis], current, self.position[axis], min(.85, .08 + .35 * dt))
                if estimate is not None:
                    self.position[axis] = estimate
                    self.fix_times[axis] = time
        if any(time - fix > MAX_HANDOFF_SCAN_AGE_NS for fix in self.fix_times):
            return None
        if not (initializing or self.extend_reference):
            return tuple(self.position)
        for axis, current in enumerate(planes):
            if self.fix_times[axis] != time:
                continue
            reference = self.references[axis]
            for local in current:
                world = local + self.position[axis]
                if all(abs(old - world) > .12 for old in reference):
                    reference.append(world)
        return tuple(self.position)


def wall_heading(rows, *, prior=None):
    """Find the dominant axis orientation, modulo 90 degrees, from adjacent hits."""
    horizontal = []
    for row in rows:
        if row["hit"] == "1":
            point = tuple(float(row[f"endpoint_{axis}_m"]) for axis in "xyz")
            horizontal.append((float(row["elevation_deg"]), float(row["bearing_deg"]), point))
    angles = []
    for (ea, aa, a), (eb, ab, b) in pairwise(horizontal):
        if ea != eb or not 2.9 < ab - aa < 3.1:
            continue
        dx, dy, dz = (end - start for start, end in zip(a, b, strict=True))
        span = math.hypot(dx, dy)
        if .035 < span < .45 and abs(dz) < .10 * span:
            angles.append(math.remainder(math.atan2(dy, dx), math.pi / 2))
    if prior is not None:
        # A recent correction disambiguates the local mode when a wall edge
        # reduces the number of usable pairs. Require fresh support close to it.
        residuals = [math.remainder(a + prior, math.pi / 2) for a in angles]
        inliers = [angle for angle in residuals if abs(angle) < math.radians(1.5)]
        if len(inliers) >= max(12, 0.20 * len(angles)):
            return prior - median(inliers)
        return None
    if len(angles) < 40:
        return None
    seed = math.atan2(sum(math.sin(4 * a) for a in angles), sum(math.cos(4 * a) for a in angles)) / 4
    aligned = [math.remainder(a - seed, math.pi / 2) for a in angles]
    inliers = sorted(a for a in aligned if abs(a) < math.radians(4))
    if len(inliers) < .24 * len(angles):
        return None
    return -math.remainder(seed + inliers[len(inliers) // 2], math.pi / 2)


def corrections(beams, through_ns, *, use_prior=False, prior=None):
    """Return corrections by pose timestamp without using room geometry or GPS."""
    with beams.open(encoding="utf-8", newline="") as file:
        for time, rows in groupby(csv.DictReader(file), lambda row: int(row["scan_time_ns"])):
            if time > through_ns:
                break
            first = next(rows)
            if float(first["sensor_z_m"]) < .8:
                continue
            scan = chain((first,), rows)
            if use_prior:
                scan = list(scan)
            angle = wall_heading(scan)
            if (angle is None and use_prior and prior is not None
                    and 0 < time - prior[0] <= MAX_HEADING_CORRECTION_AGE_NS):
                angle = wall_heading(scan, prior=prior[1])
            if angle is not None:
                prior = time, angle
                yield int(first["pose_time_ns"]), angle


def corrected_beams(source, output, offsets, positions, *, align_translation=False, lidar_horizontal=False,
                    match_surfaces=False):
    output.parent.mkdir(parents=True, exist_ok=True)
    translations = {}
    previous_xy = None
    tracker = PlaneTracker() if match_surfaces else None
    with source.open(encoding="utf-8", newline="") as infile, output.open("w", encoding="utf-8", newline="") as outfile:
        reader = csv.DictReader(infile)
        writer = csv.DictWriter(outfile, fieldnames=reader.fieldnames)
        writer.writeheader()
        for time, batch in groupby(reader, lambda row: int(row["scan_time_ns"])):
            rows = list(batch)
            stamp = int(rows[0]["pose_time_ns"])
            if lidar_horizontal and (float(rows[0]["sensor_z_m"]) < .8 or stamp not in offsets):
                continue
            if stamp in offsets:
                pivot = positions[stamp]
                for row in rows:
                    for prefix in ("sensor", "endpoint"):
                        fields = tuple(f"{prefix}_{axis}_m" for axis in "xyz")
                        point = tuple(float(row[field]) for field in fields)
                        row.update(zip(fields, drifted_point(point, pivot, 0, offsets[stamp]), strict=True))
            if tracker:
                position = positions[stamp]
                evidence = flat_returns(rows)
                planes = tuple(plane_centers([v - position[axis] for v in evidence[axis]]) for axis in range(2))
                horizontal = tracker.update(time, planes, position[:2])
                if horizontal is None:
                    continue
                shift = (horizontal[0] - position[0], horizontal[1] - position[1], grid_translation(rows)[2])
                shift_rows(rows, shift)
                translations[time] = (*horizontal, shift[2])
                writer.writerows(rows)
                continue
            if lidar_horizontal and previous_xy is not None:
                # Subsequent scans use the previous LiDAR position as their
                # prior. The original horizontal position cancels out here.
                horizontal_shift = tuple(a - b for a, b in zip(previous_xy, positions[stamp][:2], strict=True))
                shift_rows(rows, (*horizontal_shift, 0))
            else:
                horizontal_shift = (0, 0)
            if align_translation and stamp in offsets:
                shift = grid_translation(rows)
                shift_rows(rows, shift)
            else:
                shift = (0, 0, 0)
            if align_translation:
                total = (shift[0] + horizontal_shift[0], shift[1] + horizontal_shift[1], shift[2])
                position = tuple(a + b for a, b in zip(positions[stamp], total, strict=True))
                translations[time] = (*position[:2], total[2]) if lidar_horizontal else total
                previous_xy = position[:2]
            writer.writerows(rows)
    return translations


def shift_rows(rows, shift):
    for row in rows:
        for prefix in ("sensor", "endpoint"):
            for axis, delta in zip("xyz", shift, strict=True):
                field = f"{prefix}_{axis}_m"
                row[field] = float(row[field]) + delta
