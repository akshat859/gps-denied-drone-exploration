"""Replay mapping and route proposals from a GPS-free simulator flight."""

import argparse
import csv
import json
import math
from bisect import bisect_right
from collections import Counter, defaultdict
from dataclasses import dataclass, field
from itertools import groupby, pairwise, product
from pathlib import Path

from .clearance import AIRFRAME_RADIUS_M, read_trajectory
from .conflict_trial import MAX_HANDOFF_SCAN_AGE_NS, VIEW_RANGE_M, ScanHistory
from .frontier_3d import plan, plan_survey, swept_cells
from .lidar_heading import corrected_beams, corrections, plane_centers, shift_rows
from .lidar_odometry import surface_axes, surface_coordinates
from .multilevel import free_voxels, read_room
from .planned_leg import first_leg, landing_column_clear, mapping_evidence, read_capture
from .px4_pose_trial import gazebo_poses, project, px4_poses, scan_times
from .replay import LIDAR_OFFSET, MAX_SKEW_NS, timestamp_ns
from .stage1 import CELL_SIZE_M
from .vertical_trial import ROUTE_BUDGET_M, TRACKING_RESERVE_M, clearance_bound
from .voxel_coverage import FACE_TOLERANCE_M, write_map

MAP_SCAN_INTERVAL_NS = 200_000_000
ENVELOPE_RADIUS_M = AIRFRAME_RADIUS_M + TRACKING_RESERVE_M
GRID_ALIGNMENT_LIMIT_M = 0.06
GRID_ALIGNMENT_SPREAD_M = 0.025
PAIRED_HEIGHT_ALIGNMENT_LIMIT_M = 0.10
FLOOR_CHECK_RANGE_M = 0.22
FACE_PATCH_MIN_SCANS = 3
FACE_PATCH_EDGE_M = 0.02
FACE_PATCH_RANGE_M = 0.06
RANGE_AWARE_MIN_SCANS = 8
MAX_PLANE_RESIDUAL_M = 0.10
BEAM_ANGULAR_RESIDUAL = 0.01
CONFLICT_CLEAR_SCANS = 30
CONFLICT_FREE_TO_HIT_RATIO = 10
CONFLICT_VIEW_SEPARATION_M = CELL_SIZE_M
MAX_VERIFICATION_HOLD_S = 60.0
VERIFICATION_TRAVEL_S_PER_M = 6.0  # 1.5 times the 0.25 m/s commanded travel time.


def grid_shift(rows, *, pair_floor_height=False, verify_floor=False):
    """Align supported plane coordinates to the grid when their offsets agree."""
    shifts = []
    for axis, values in enumerate(surface_coordinates(rows)):
        planes = plane_centers(values)
        offsets = [-math.remainder(value, CELL_SIZE_M) for value in planes]
        limit = GRID_ALIGNMENT_LIMIT_M
        if (pair_floor_height and axis == 2 and len(planes) >= 2
                and abs(planes[0]) <= PAIRED_HEIGHT_ALIGNMENT_LIMIT_M and planes[-1] - planes[0] >= 1.0):
            limit = PAIRED_HEIGHT_ALIGNMENT_LIMIT_M
        shift = 0.0
        if offsets and max(map(abs, offsets)) <= limit and max(offsets) - min(offsets) <= GRID_ALIGNMENT_SPREAD_M:
            shift = sum(offsets) / len(offsets)
        if (verify_floor and axis == 2 and planes and abs(planes[0]) <= FLOOR_CHECK_RANGE_M
                and abs(planes[0] + shift) > FACE_TOLERANCE_M):
            return None
        shifts.append(shift)
    return tuple(shifts)


def register_beams(source, output, accepted, *, resolve_face_ties=False, track_surface_patches=False,
                   patch_counts=None, pair_floor_height=False, range_aware=False, neighboring_tiles=False,
                   grazing_surfaces=None, top_support=None, excluded_surface_cells=(), minimum_wall_incidence=0.25,
                   guard_depth_edges=False, surface_normal_consistency=False):
    output.parent.mkdir(parents=True, exist_ok=True)
    shifts = []
    if patch_counts is None:
        patch_counts = Counter()
    for face in list(patch_counts):
        if face[2] in excluded_surface_cells:
            del patch_counts[face]
    if top_support is not None:
        for cell in list(top_support):
            if cell in excluded_surface_cells:
                del top_support[cell]
    with source.open(encoding="utf-8", newline="") as file, output.open("w", encoding="utf-8", newline="") as target:
        reader = csv.DictReader(file)
        fields = [*reader.fieldnames, "surface_axis"] if resolve_face_ties else reader.fieldnames
        if track_surface_patches:
            fields = [*fields, "surface_patch", "rejected_surface_patch"]
        if grazing_surfaces is not None:
            fields = [*fields, "surface_only"]
        if top_support is not None:
            fields = [*fields, "grazing_candidate"]
        if guard_depth_edges:
            fields = [*fields, "free_range_m"]
        writer = csv.DictWriter(target, fieldnames=fields)
        writer.writeheader()
        for stamp, group in groupby(reader, lambda row: int(row["scan_time_ns"])):
            if stamp not in accepted:
                continue
            rows = list(group)
            hit_rows = [{key: float(row[key]) for key in ("elevation_deg", "bearing_deg", "endpoint_x_m",
                                                         "endpoint_y_m", "endpoint_z_m")}
                        for row in rows if row["hit"] == "1"]
            shift = grid_shift(hit_rows, pair_floor_height=pair_floor_height, verify_floor=pair_floor_height)
            if shift is None:
                continue
            shift_rows(rows, shift)
            if resolve_face_ties or track_surface_patches or guard_depth_edges:
                hits = {(round(float(row["elevation_deg"]) / 15), round(float(row["bearing_deg"]) / 3)): row
                        for row in rows if row["hit"] == "1"}
                points = {key: tuple(row[f"endpoint_{axis}_m"] for axis in "xyz") for key, row in hits.items()}
                normals = dict(surface_axes(points))
            if guard_depth_edges:
                for row in rows:
                    key = (round(float(row["elevation_deg"]) / 15), round(float(row["bearing_deg"]) / 3))
                    distance = float(row["range_m"])
                    neighbors = [float(hits[neighbor]["range_m"])
                                 for neighbor in ((key[0], key[1] - 1), (key[0], key[1] + 1))
                                 if neighbor in hits]
                    if neighbors and distance - min(neighbors) > max(CELL_SIZE_M, .1 * distance):
                        row["free_range_m"] = max(0.0, min(neighbors) - FACE_TOLERANCE_M)
            if resolve_face_ties:
                for key, axis in supported_face_axes(points, normals):
                    hits[key]["surface_axis"] = axis
            if track_surface_patches:
                observed = set()
                steep_tops = set()
                for key, row in hits.items():
                    endpoint = points[key]
                    start = tuple(row[f"sensor_{axis}_m"] for axis in "xyz")
                    patch = matched_surface_patch(start, endpoint, patch_counts)
                    if patch is None and range_aware:
                        patch = nearby_supported_plane(start, endpoint, patch_counts, normals.get(key),
                                                       neighboring_tiles=neighboring_tiles)
                    if patch is None and grazing_surfaces is not None and key[0] == 0:
                        patch = grazing_top_tile(start, endpoint, grazing_surfaces)
                        if patch is not None:
                            row["surface_only"] = "1"
                    if patch is None and top_support is not None and key[0] == 0:
                        face = grazing_top_face(start, endpoint)
                        if face is not None:
                            x, y, z = face[2]
                            row["grazing_candidate"] = f"{x}/{y}/{z}"
                    if patch is not None:
                        axis, _, cell = patch
                        current_axis = row.get("surface_axis")
                        normal = (int(current_axis) if current_axis not in (None, "") else normals.get(key))
                        label = "/".join(map(str, (axis, *cell)))
                        if surface_normal_consistency and normal is not None and axis != normal:
                            # Veto an existing association; do not select an alternative
                            # or relax the original ambiguous-match/support rules.
                            row["rejected_surface_patch"] = label
                            row.pop("surface_only", None)
                        else:
                            row["surface_patch"] = label
                    axis = normals.get(key)
                    if axis is None:
                        axis = wall_segment_axis(points, key, start, minimum_incidence=minimum_wall_incidence)
                    if axis is not None:
                        tile = observed_surface_patch(start, endpoint, axis)
                        if tile is not None and tile[2] not in excluded_surface_cells:
                            observed.add(tile)
                            if (top_support is not None and tile[:2] == (2, -1) and tile[2][2] >= 0
                                    and key[0] < 0 and start[2] - endpoint[2] >= 0.35 * math.dist(start, endpoint)):
                                steep_tops.add(tile[2])
                # A scan contributes at most once per tile and cannot support its own returns.
                patch_counts.update(observed)
                if top_support is not None:
                    top_support.update(steep_tops)
            writer.writerows(rows)
            shifts.append(shift)
    return shifts


def wall_segment_axis(points, key, start, *, minimum_incidence=0.25):
    """Detect a wall segment in a single LiDAR elevation ring."""
    ring, bearing = key
    left = points.get((ring, bearing - 1))
    right = points.get((ring, bearing + 1))
    if left is None or right is None:
        return None
    point = points[key]
    distance = math.dist(start, point)
    for axis, tangent in ((0, 1), (1, 0)):
        if (abs(point[axis] - start[axis]) >= minimum_incidence * distance
                and abs(math.remainder(point[axis], CELL_SIZE_M)) <= FACE_TOLERANCE_M
                and abs(left[tangent] - right[tangent]) >= 0.075
                and min(left[tangent], right[tangent]) < point[tangent] < max(left[tangent], right[tangent])
                and max(abs(left[axis] - point[axis]), abs(right[axis] - point[axis])) <= 0.012):
            return axis
    return None


def observed_surface_patch(start, point, axis):
    """Locate an interior planar observation on the grid face it supports."""
    index = round(point[axis] / CELL_SIZE_M)
    if abs(point[axis] - index * CELL_SIZE_M) > FACE_TOLERANCE_M:
        return None
    if any(abs(math.remainder(value, CELL_SIZE_M)) < FACE_TOLERANCE_M
           for i, value in enumerate(point) if i != axis):
        return None
    sign = 1 if point[axis] > start[axis] else -1
    cell = tuple(index - (sign < 0) if i == axis else math.floor(value / CELL_SIZE_M)
                 for i, value in enumerate(point))
    return axis, sign, cell


def matched_surface_patch(start, point, counts):
    """Resolve an edge or grazing return against previously observed face tiles."""
    near = [i for i, value in enumerate(point)
            if abs(math.remainder(value, CELL_SIZE_M)) <= FACE_TOLERANCE_M]
    if not near:
        return None
    delta = tuple(b - a for a, b in zip(start, point, strict=True))
    distance = math.hypot(*delta)
    if len(near) == 1 and abs(delta[near[0]]) >= 0.2 * distance:
        return None
    matches = []
    for axis in near:
        step = delta[axis]
        if step == 0:
            continue
        index = round(point[axis] / CELL_SIZE_M)
        scale = (index * CELL_SIZE_M - start[axis]) / step
        range_shift = (scale - 1) * distance
        if scale <= 0 or abs(range_shift) > FACE_PATCH_RANGE_M:
            continue
        sign = 1 if step > 0 else -1
        crossing = tuple(a + scale * d for a, d in zip(start, delta, strict=True))
        tile_at_crossing = tuple(index - (sign < 0) if i == axis else math.floor(value / CELL_SIZE_M)
                                 for i, value in enumerate(crossing))
        key = axis, sign, tile_at_crossing
        if counts.get(key, 0) >= FACE_PATCH_MIN_SCANS:
            matches.append((range_shift, key))
            continue
        tiles = [(index - (sign < 0),) if i == axis else
                 range(math.floor((value - FACE_PATCH_EDGE_M) / CELL_SIZE_M),
                       math.floor((value + FACE_PATCH_EDGE_M) / CELL_SIZE_M) + 1)
                 for i, value in enumerate(crossing)]
        nearby = [(axis, sign, cell) for cell in product(*tiles)
                  if counts.get((axis, sign, cell), 0) >= FACE_PATCH_MIN_SCANS]
        if len(nearby) == 1:
            matches.append((range_shift, nearby[0]))
    if matches and len({key[2] for _, key in matches}) == 1:
        return min(matches)[1]
    return None


def nearby_supported_plane(start, endpoint, counts, normal=None, *, neighboring_tiles=False):
    """Place a range-uncertain return on one previously measured same-side face tile."""
    axes = range(3) if normal is None else (normal,)
    matches = []
    for match, edge_tolerance in nearby_faces(start, endpoint, axes, neighboring_tiles=neighboring_tiles):
        if counts.get(match, 0) >= RANGE_AWARE_MIN_SCANS:
            matches.append(match)
        elif neighboring_tiles:
            candidates = [face for face in face_neighbors(match, endpoint, edge_tolerance)
                          if counts.get(face, 0) >= RANGE_AWARE_MIN_SCANS]
            if len(candidates) == 1:
                matches.append(candidates[0])
            elif len(candidates) == 2:
                shared = coplanar_edge_patch(start, endpoint, candidates, edge_tolerance)
                if shared is not None:
                    matches.append(shared)
    return matches[0] if len(matches) == 1 else None


def coplanar_edge_patch(start, endpoint, candidates, tolerance):
    """Resolve a tile seam only when two supported coplanar tiles share an edge."""
    first, second = candidates
    axis, side, cell = first
    other_axis, other_side, other = second
    if (axis != other_axis or side != other_side or cell[axis] != other[axis]
            or sum(abs(a - b) for a, b in zip(cell, other, strict=True)) != 1):
        return None
    plane = (cell[axis] + (side < 0)) * CELL_SIZE_M
    step = endpoint[axis] - start[axis]
    if step == 0:
        return None
    scale = (plane - start[axis]) / step
    crossing = tuple(a + scale * (b - a) for a, b in zip(start, endpoint, strict=True))

    def gap(face):
        return math.hypot(*(max(index * CELL_SIZE_M - crossing[i],
                               crossing[i] - (index + 1) * CELL_SIZE_M, 0)
                            for i, index in enumerate(face[2]) if i != axis))

    # Both measured tiles must support the same small neighborhood of the
    # ray-plane intersection. Disconnected or diagonal tiles cannot fill a gap.
    if max(gap(first), gap(second)) > tolerance:
        return None
    return min(candidates, key=lambda face: (gap(face), face))


def nearby_faces(start, endpoint, axes, *, neighboring_tiles, minimum_incidence=0.0):
    """Locate same-side grid faces within the range-dependent endpoint tolerance."""
    distance = math.dist(start, endpoint)
    tolerance = min(MAX_PLANE_RESIDUAL_M, FACE_TOLERANCE_M + BEAM_ANGULAR_RESIDUAL * distance)
    edge_tolerance = min(0.08, 0.025 + 0.008 * distance)
    for axis in axes:
        index = round(endpoint[axis] / CELL_SIZE_M)
        face = index * CELL_SIZE_M
        separation = face - start[axis]
        step = endpoint[axis] - start[axis]
        if (abs(endpoint[axis] - face) > tolerance or abs(separation) < FACE_TOLERANCE_M
                or separation * step <= 0 or abs(step) < minimum_incidence * distance):
            continue
        if not neighboring_tiles and any(abs(math.remainder(value, CELL_SIZE_M)) < FACE_TOLERANCE_M
                                         for i, value in enumerate(endpoint) if i != axis):
            continue
        side = 1 if separation > 0 else -1
        cell = tuple(index - (side < 0) if i == axis else math.floor(value / CELL_SIZE_M)
                     for i, value in enumerate(endpoint))
        yield (axis, side, cell), edge_tolerance


def face_neighbors(face, endpoint, edge_tolerance):
    axis, side, cell = face
    spans = [(cell[i],) if i == axis else
             range(math.floor((value - edge_tolerance) / CELL_SIZE_M),
                   math.floor((value + edge_tolerance) / CELL_SIZE_M) + 1)
             for i, value in enumerate(endpoint)]
    return ((axis, side, tile) for tile in product(*spans) if tile != cell)


def provisional_wall_faces(row, cell):
    """Find plausible wall tiles for a hit still on the free side of a face."""
    if row.get("surface_patch") or row.get("surface_only") or row.get("grazing_candidate"):
        return ()
    axis = row.get("surface_axis")
    if axis == "2":
        return ()
    endpoint = tuple(float(row[f"endpoint_{a}_m"]) for a in "xyz")
    if all(abs(math.remainder(p, CELL_SIZE_M)) > MAX_PLANE_RESIDUAL_M for p in endpoint[:2]):
        return ()
    start = tuple(float(row[f"sensor_{a}_m"]) for a in "xyz")
    axes = (int(axis),) if axis else (0, 1)
    faces = list(nearby_faces(start, endpoint, axes, neighboring_tiles=True, minimum_incidence=0.18))
    if len(faces) != 1:
        return ()
    face, edge_tolerance = faces[0]
    axis, side, destination = face
    if destination[axis] - cell[axis] != side:
        return ()
    return tuple(sorted(key for key in (face, *face_neighbors(face, endpoint, edge_tolerance))
                        if sum(abs(a - b) for a, b in zip(cell, key[2], strict=True)) <= 2))


def grazing_top_tile(start, endpoint, counts):
    """Assign a near-horizontal hit to an independently measured raised top face."""
    key = grazing_top_face(start, endpoint)
    return key if key is not None and counts.get(key, 0) >= RANGE_AWARE_MIN_SCANS else None


def grazing_top_face(start, endpoint):
    """Locate the raised face that a nearly level return may have grazed."""
    index = round(endpoint[2] / CELL_SIZE_M)
    plane = index * CELL_SIZE_M
    distance = math.dist(start, endpoint)
    if (index < 1 or not 0 < start[2] - plane <= 0.12
            or not 0 < endpoint[2] - plane <= min(0.085, 0.03 + 0.018 * distance)
            or abs(endpoint[2] - start[2]) > 0.10 * distance):
        return None
    cell = math.floor(endpoint[0] / CELL_SIZE_M), math.floor(endpoint[1] / CELL_SIZE_M), index - 1
    return 2, -1, cell


def supported_face_axes(points, supported=None):
    """Extend a measured planar patch to nearby returns on the same surface."""
    if supported is None:
        supported = dict(surface_axes(points))
    yield from supported.items()
    for (elevation, bearing), point in points.items():
        if (elevation, bearing) in supported:
            continue
        if sum(abs(math.remainder(value, CELL_SIZE_M)) <= FACE_TOLERANCE_M for value in point) < 2:
            continue
        counts = [0, 0, 0]
        for row in range(elevation - 1, elevation + 2):
            for col in range(bearing - 4, bearing + 5):
                key = row, col
                axis = supported.get(key)
                if axis is None:
                    continue
                neighbor = points[key]
                if abs(point[axis] - neighbor[axis]) <= 0.012 and math.dist(point, neighbor) <= 0.40:
                    counts[axis] += 1
        axes = [axis for axis, count in enumerate(counts) if count >= 2]
        if len(axes) == 1:
            yield (elevation, bearing), axes[0]


@dataclass
class ReplayState:
    history: ScanHistory = field(default_factory=ScanHistory)
    ever_free: set = field(default_factory=set)
    last_scan: int | None = None
    count: int = 0
    grazing_returns: Counter = field(default_factory=Counter)
    wall_returns: Counter = field(default_factory=Counter)
    clear_scans: Counter = field(default_factory=Counter)
    free_origins: dict = field(default_factory=dict)
    diverse_free: set = field(default_factory=set)
    firm_clear_scans: Counter = field(default_factory=Counter)
    firm_free_origins: dict = field(default_factory=dict)
    firm_diverse_free: set = field(default_factory=set)

    def observe_reconfirmation(self, free, hits, position, *, provisional_hits=()):
        """Require fresh free observations from separated viewpoints after a hit."""
        for cell in hits:
            self.clear_scans.pop(cell, None)
            self.free_origins.pop(cell, None)
            self.diverse_free.discard(cell)
        for cell in hits - set(provisional_hits):
            self.firm_clear_scans.pop(cell, None)
            self.firm_free_origins.pop(cell, None)
            self.firm_diverse_free.discard(cell)
        if position is None:
            return
        for cell in free - hits:
            if self.history.returns[cell] <= 1:
                continue
            self.clear_scans[cell] += 1
            first = self.free_origins.setdefault(cell, position)
            if math.dist(first, position) >= CONFLICT_VIEW_SEPARATION_M:
                self.diverse_free.add(cell)
            self.firm_clear_scans[cell] += 1
            first_firm = self.firm_free_origins.setdefault(cell, position)
            if math.dist(first_firm, position) >= CONFLICT_VIEW_SEPARATION_M:
                self.firm_diverse_free.add(cell)

    def classify(self, reconfirm_conflicts=False):
        free, blocked = self.history.classify(3, 3)
        if reconfirm_conflicts:
            confirmed = {cell for cell in self.diverse_free & blocked
                         if self.clear_scans[cell] >= CONFLICT_CLEAR_SCANS
                         and self.history.free[cell] >= CONFLICT_FREE_TO_HIT_RATIO * self.history.returns[cell]}
            pending = self.pending_hits()
            confirmed.update(cell for cell in self.firm_diverse_free & blocked
                             if not pending[cell] and self.firm_clear_scans[cell] >= CONFLICT_CLEAR_SCANS
                             and self.history.free[cell] >= CONFLICT_FREE_TO_HIT_RATIO * self.history.returns[cell])
            free.update(confirmed)
            blocked.difference_update(confirmed)
        return free, blocked

    def pending_hits(self):
        pending = Counter()
        for groups in (self.grazing_returns, self.wall_returns):
            for (cell, _), scans in groups.items():
                pending[cell] += scans
        return pending

    def required_free_scans(self, cell):
        """Return the remaining count deficit without changing classification."""
        if not self.history.returns[cell]:
            return max(0, 3 - self.history.free[cell])
        if self.history.returns[cell] == 1:
            return max(0, 3 - self.history.free[cell], 3 - self.history.confirmations[cell])
        recent = self.clear_scans[cell]
        if not self.pending_hits()[cell]:
            recent = max(recent, self.firm_clear_scans[cell])
        return max(0, CONFLICT_CLEAR_SCANS - recent,
                   CONFLICT_FREE_TO_HIT_RATIO * self.history.returns[cell] - self.history.free[cell])

    def verification_targets(self, position, cells):
        """Require a new viewpoint when a conflicting cell still lacks diversity."""
        pending = self.pending_hits()
        eligible = set()
        for cell in cells:
            origin = self.free_origins.get(cell, self.firm_free_origins.get(cell))
            if (self.history.returns[cell] <= 1 or cell in self.diverse_free
                    or not pending[cell] and cell in self.firm_diverse_free or origin is None
                    or math.dist(position, origin) >= CONFLICT_VIEW_SEPARATION_M):
                eligible.add(cell)
        return eligible

    def verification_plan(self, cells, route_distance_m):
        """Estimate achievable confirmations and choose a bounded observation time."""
        deficits = {cell: max(1, self.required_free_scans(cell)) for cell in cells}
        if not deficits:
            return dict(score=(0.0, 0.0), hold_s=4.0, required_free_scans=0,
                        expected_confirmations=0, fractional_progress=0.0, target_cells=())
        interval = MAP_SCAN_INTERVAL_NS / 1e9
        holds = {4.0, *(min(MAX_VERIFICATION_HOLD_S, max(4.0, (need + 2) * interval))
                        for need in deficits.values())}
        best = None
        for hold in sorted(holds):
            capacity = max(0, math.floor(hold / interval + 1e-9) - 2)
            confirmable = {cell for cell, need in deficits.items() if need <= capacity}
            completed = len(confirmable)
            progress = sum(min(1.0, capacity / need) for need in deficits.values())
            duration = VERIFICATION_TRAVEL_S_PER_M * route_distance_m + hold
            score = completed / duration, progress / duration
            if best is None or score > best["score"]:
                targets = confirmable or set(deficits)
                best = dict(score=score, hold_s=hold,
                            required_free_scans=max(deficits[cell] for cell in targets),
                            expected_confirmations=completed, fractional_progress=progress,
                            target_cells=tuple(sorted(targets)))
        return best

    def firm_returns(self):
        return self.history.returns - self.pending_hits()

    def reconcile_grazing(self, support, *, reconfirm_conflicts=False):
        """Retire only provisional hit counts above independently occupied top faces."""
        firm = self.firm_returns()
        occupied = self.classify(reconfirm_conflicts)[1]
        trusted_tops = {surface for surface, count in support.items() if count >= RANGE_AWARE_MIN_SCANS
                        and firm[surface] >= 3 and surface in occupied}
        return self.retire_returns(self.grazing_returns,
                                   lambda surfaces: all(surface in trusted_tops for surface in surfaces))

    def reconcile_walls(self, support, *, reconfirm_conflicts=False):
        """Retire a scan hit only when every ray has one independently occupied wall tile."""
        firm = self.firm_returns()
        occupied = self.classify(reconfirm_conflicts)[1]
        trusted = {face for face, count in support.items() if face[0] < 2
                   and count >= RANGE_AWARE_MIN_SCANS and firm[face[2]] >= 3 and face[2] in occupied}
        return self.retire_returns(self.wall_returns,
                                   lambda options: all(len(trusted.intersection(ray)) == 1 for ray in options))

    def retire_returns(self, pending, supported):
        retired = 0
        for (target, options), scans in list(pending.items()):
            if not supported(options):
                continue
            remaining = self.history.returns[target] - scans
            if remaining:
                self.history.returns[target] = remaining
            else:
                self.history.returns.pop(target)
                self.history.confirmations.pop(target, None)
            del pending[target, options]
            retired += scans
        return retired


def return_evidence(beams, *, repair_walls=False):
    """Distinguish scan hits made exclusively by one kind of provisional ray."""
    grazing, walls, firm = defaultdict(set), defaultdict(set), set()

    def record(row, cell):
        candidate = row.get("grazing_candidate")
        if candidate:
            x, y, z = map(int, candidate.split("/"))
            if cell[2] == z + 1 and abs(cell[0] - x) + abs(cell[1] - y) <= 1:
                grazing[cell].add((x, y, z))
                return
        if repair_walls:
            options = provisional_wall_faces(row, cell)
            if options:
                walls[cell].add(options)
                return
        firm.add(cell)

    for stamp, free, hits in mapping_evidence(beams, observe_return=record):
        provisional_tops = {(cell, tuple(sorted(tiles))) for cell, tiles in grazing.items()
                            if cell not in firm and cell not in walls}
        provisional_walls = {(cell, tuple(sorted(options))) for cell, options in walls.items()
                             if cell not in firm and cell not in grazing}
        yield stamp, free, hits, provisional_tops, provisional_walls
        grazing.clear()
        walls.clear()
        firm.clear()


def replay_map(beams, poses, checkpoints, accepted, *, incomplete_checkpoint=None, require_clear_descent=False,
               state=None, excluded_goals=(), propose_route=True, reobserve_conflicts=False,
               fallback_reobserve_conflicts=False, surface_targets=(), top_support=None, wall_support=None,
               reconfirm_conflicts=False, survey_view_model=None, survey_state=None, survey_budget_m=None,
               verification_view_model=None, verification_refine_model=None, early_verification=False):
    """Classify scans and propose paths using only the supplied poses and beams."""
    if state is None:
        state = ReplayState()
    history = state.history
    scan_positions = {stamp: point for stamp, point, _ in poses} if reconfirm_conflicts else {}
    evidence = (return_evidence(beams, repair_walls=wall_support is not None)
                if top_support is not None or wall_support is not None
                else ((*row, (), ()) for row in mapping_evidence(beams)))
    scans = (row for row in evidence if row[0] in accepted)
    pending = next(scans, None)
    # Track transitions into the free set so transient false-free cells can be
    # detected later without feeding room geometry into mapping.
    decisions = []
    for label, stamp in checkpoints:
        while pending and pending[0] <= stamp - MAX_SKEW_NS:
            state.last_scan, new_free, hits, grazing, walls = pending
            history.update(new_free, hits)
            state.grazing_returns.update(grazing)
            state.wall_returns.update(walls)
            if reconfirm_conflicts:
                provisional = {cell for groups in (grazing, walls) for cell, _ in groups}
                state.observe_reconfirmation(new_free, hits, scan_positions.get(state.last_scan),
                                             provisional_hits=provisional)
            state.ever_free.update(state.classify(reconfirm_conflicts)[0])
            state.count += 1
            pending = next(scans, None)
        retired = (state.reconcile_grazing(top_support, reconfirm_conflicts=reconfirm_conflicts)
                   if top_support is not None else 0)
        walls_retired = (state.reconcile_walls(wall_support, reconfirm_conflicts=reconfirm_conflicts)
                         if wall_support is not None else 0)
        free, blocked = state.classify(reconfirm_conflicts)
        reconfirmed = len(free - history.classify(3, 3)[0])
        state.ever_free.update(free)
        i = bisect_right(poses, stamp, key=lambda pose: pose[0]) - 1
        if i < 0 or stamp - poses[i][0] > MAX_SKEW_NS:
            raise ValueError(f"missing a fresh position estimate at {label}")
        pose_stamp, position, _ = poses[i]
        envelope = swept_cells(position, position, ENVELOPE_RADIUS_M)
        last_scan = state.last_scan
        conflict_view = False
        survey = {}
        if label == incomplete_checkpoint:
            outcome, candidate = "incomplete_survey", ()
        elif last_scan is None or stamp - last_scan > MAX_HANDOFF_SCAN_AGE_NS:
            outcome, candidate = "stale_observation", ()
        elif not propose_route:
            outcome, candidate = "map_updated", ()
        elif survey_view_model is not None:
            conflicts = {cell for cell in blocked if history.free[cell] >= 3}
            def verification_view(point, targets, traversable, view_range, sensor_height):
                eligible = state.verification_targets(point, targets) if reconfirm_conflicts else targets
                model = verification_view_model or survey_view_model
                return model(point, eligible, traversable, view_range, sensor_height)

            def verification_score(point, targets, distance):
                return state.verification_plan(targets, distance)["score"]

            def refine_verification(point, targets, traversable, view_range, sensor_height):
                eligible = state.verification_targets(point, targets) if reconfirm_conflicts else targets
                return verification_refine_model(point, eligible, traversable, view_range, sensor_height)

            outcome, candidate, survey = plan_survey(
                position, free, blocked, ROUTE_BUDGET_M, ENVELOPE_RADIUS_M,
                view_range_m=VIEW_RANGE_M, sensor_height_m=LIDAR_OFFSET[2],
                view_model=survey_view_model, excluded_goals=excluded_goals, reobserve=conflicts,
                previous=survey_state, prefer_conflicts=reobserve_conflicts,
                max_goal_distance_m=survey_budget_m, verification_view_model=verification_view,
                verification_score=verification_score if reconfirm_conflicts else None,
                verification_refine=refine_verification if verification_refine_model is not None else None,
                early_verification=early_verification)
            survey_state = survey
            conflict_view = survey.get("survey_kind") == "conflicts"
            if conflict_view and reconfirm_conflicts:
                estimate = state.verification_plan(map(tuple, survey["survey_target_voxels"]),
                                                   survey["survey_full_route_distance_m"])
                survey.update(survey_required_free_scans=estimate["required_free_scans"],
                              survey_target_voxels=estimate["target_cells"],
                              survey_expected_confirmations=estimate["expected_confirmations"],
                              survey_confirmation_rate=estimate["score"][0],
                              survey_hold_s=4.0 if survey["survey_transit"] else estimate["hold_s"])
        else:
            targets = ({cell for cell in blocked if history.free[cell] >= 3}
                       if reobserve_conflicts or fallback_reobserve_conflicts else set())
            options = dict(view_range_m=VIEW_RANGE_M, sensor_height_m=LIDAR_OFFSET[2],
                           require_clear_descent=require_clear_descent, excluded_goals=excluded_goals)
            conflict_view = bool(reobserve_conflicts and targets)
            tops = targets.intersection(surface_targets)
            outcome, candidate = plan(position, free, blocked, ROUTE_BUDGET_M, ENVELOPE_RADIUS_M,
                                      reobserve=targets if conflict_view else (),
                                      surface_targets=tops if conflict_view else (), **options)
            if outcome == "no_frontier_within_budget" and fallback_reobserve_conflicts and targets and not conflict_view:
                outcome, candidate = plan(position, free, blocked, ROUTE_BUDGET_M, ENVELOPE_RADIUS_M,
                                          reobserve=targets, surface_targets=tops, **options)
                conflict_view = bool(candidate)
        decisions.append((dict(checkpoint=label, time_ns=stamp, pose_time_ns=pose_stamp, position_m=position,
                               last_scan_age_s=(stamp - last_scan) / 1e9 if last_scan is not None else None,
                               scans=state.count, outcome=outcome, candidate_waypoints_m=candidate,
                               conflict_reobservation=conflict_view, grazing_returns_retired=retired,
                               wall_returns_retired=walls_retired,
                               reconfirmed_conflicts=reconfirmed,
                               unknown_envelope_voxels=sorted(envelope - free - blocked),
                               blocked_envelope_voxels=sorted(envelope & blocked), **survey),
                          free, blocked, state.ever_free.copy()))
    return history, decisions


def score_map(output, label, history, decisions, truth, room, obstacles, *, east_boundary_m=None):
    output.mkdir(parents=True, exist_ok=True)
    reference = free_voxels(room, obstacles)
    east_sector = ({cell for cell in reference if cell[0] * CELL_SIZE_M >= east_boundary_m}
                   if east_boundary_m is not None else None)
    report = []
    for decision, free, blocked, ever in decisions:
        false = ever - reference
        outside = {v for v in false if any(not 0 <= i * CELL_SIZE_M < size
                                           for i, size in zip(v, room, strict=True))}
        i = bisect_right(truth, decision["pose_time_ns"], key=lambda pose: pose[0]) - 1
        if i < 0 or decision["pose_time_ns"] - truth[i][0] > MAX_SKEW_NS:
            raise ValueError("missing reference position for route scoring")
        bias = tuple(a - b for a, b in zip(decision["position_m"], truth[i][1], strict=True))
        path = first_leg(decision["candidate_waypoints_m"])
        physical = tuple(tuple(p - e for p, e in zip(point, bias, strict=True)) for point in path)
        clearance = clearance_bound(physical, room, obstacles) if physical else None
        landing_clear = landing_column_clear(physical, obstacles) if physical else None
        report.append(dict(decision, confirmed_reference_free=len(free & reference),
                           reference_free_total=len(reference), occupied_ever_marked_free=sorted(false - outside),
                           outside_ever_marked_free=sorted(outside),
                           false_free_at_checkpoint=sorted(free - reference),
                           first_leg_length_m=sum(math.dist(a, b) for a, b in pairwise(path)),
                           physical_first_leg_clearance_m=clearance, physical_landing_column_clear=landing_clear,
                           proposal_passed=bool(path and clearance >= TRACKING_RESERVE_M and landing_clear and not false)))
        if east_sector is not None:
            report[-1].update(east_sector_confirmed_free=len(free & east_sector),
                              east_sector_reference_free=len(east_sector))
    _, free, blocked, _ = decisions[-1]
    write_map(output / "coverage.svg", room, free, blocked)
    with (output / "voxels.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(("east_index", "north_index", "height_index", "free_scans", "return_scans", "classification"))
        for cell in sorted(history.free.keys() | history.returns.keys()):
            status = "free" if cell in free else "blocked" if cell in blocked else "unknown"
            writer.writerow((*cell, history.free[cell], history.returns[cell], status))
    return {"pose_source": label, "checkpoints": report}


def compare(run, output, world, origin, *, include_turn_scans=False, register_grid=False, reuse_beams=None,
            east_boundary_m=None, allow_incomplete=False, resolve_face_ties=False, track_surface_patches=False):
    from pyulog import ULog

    events = json.loads((run / "hover_events.json").read_text(encoding="utf-8"))
    flight = json.loads((run / "leg_report.json").read_text(encoding="utf-8"))
    if ((not flight["passed"] and not allow_incomplete) or flight["gps_aiding_enabled"] or flight["gps_fused"]):
        raise ValueError("expected a passed flight with GPS aiding disabled")
    checkpoints = [("before_turn", events["turn_start_ns"]), ("after_turn", events["turn_end_ns"])]
    incomplete_checkpoint = None
    for name in ("low", "north", "east", "far_side"):
        key = f"{name}_survey"
        if "turn_end_ns" in events.get(key, {}):
            checkpoints.append((f"after_{key}", events[key]["turn_end_ns"]))
        elif "turn_last_sample_ns" in events.get(key, {}) and allow_incomplete:
            incomplete_checkpoint = f"during_{key}"
            checkpoints.append((incomplete_checkpoint, events[key]["turn_last_sample_ns"]))
            break
    if allow_incomplete and "interrupted_transit_ns" in events:
        incomplete_checkpoint = "during_transit"
        checkpoints.append((incomplete_checkpoint, events["interrupted_transit_ns"]))
    end = checkpoints[-1][1]
    log = ULog(str(run / "flight.ulg"), ["vehicle_local_position", "vehicle_attitude"])
    poses = [(t, tuple(p + o for p, o in zip(point, origin, strict=True)), q)
             for t, point, q in px4_poses(log) if t <= end]
    raw = (reuse_beams or output) / "px4" / "beams.csv"
    corrected = (reuse_beams or output) / "lidar_heading" / "beams.csv"
    if reuse_beams:
        if reuse_beams.resolve() == output.resolve():
            raise ValueError("use a separate output directory for the registration comparison")
        previous = json.loads((reuse_beams / "report.json").read_text(encoding="utf-8"))
        if (previous["include_turn_scans"] != include_turn_scans or tuple(previous["launch_origin_enu_m"]) != origin
                or [c["time_ns"] for c in previous["maps"][0]["checkpoints"]] != [t for _, t in checkpoints]):
            raise ValueError("beam capture does not match the requested replay checkpoints and configuration")
    else:
        captured, _ = read_capture(run / "scans.jsonl", 0, end - MAX_SKEW_NS)
        scans = []
        for scan in captured:
            stamp = timestamp_ns(scan)
            if stamp < events["climb_start_ns"]:
                continue
            if not scans or stamp - timestamp_ns(scans[-1]) >= MAP_SCAN_INTERVAL_NS:
                scans.append(scan)
        project(poses, scans, raw, steady_poses=not include_turn_scans)
    offsets = dict(corrections(raw, end))
    if not reuse_beams:
        corrected_beams(raw, corrected, offsets, {t: p for t, p, _ in poses})

    # Build the two estimated maps before loading Gazebo model poses.
    accepted = set(scan_times(raw, end))
    if include_turn_scans:
        # Apply the same scan selection to all maps in this comparison.
        # A scan must provide a wall heading to join the moving-scan trial.
        with raw.open(encoding="utf-8", newline="") as file:
            accepted = {int(row["scan_time_ns"]) for row in csv.DictReader(file)
                        if int(row["pose_time_ns"]) in offsets}
    builds = []
    if register_grid:
        registered = output / "lidar_grid" / "beams.csv"
        shifts = register_beams(corrected, registered, accepted, resolve_face_ties=resolve_face_ties,
                                track_surface_patches=track_surface_patches)
        builds.append(("lidar_grid", *replay_map(registered, poses, checkpoints, accepted,
                                                 incomplete_checkpoint=incomplete_checkpoint)))
    if not reuse_beams:
        builds.extend((name, *replay_map(beams, poses, checkpoints, accepted,
                                         incomplete_checkpoint=incomplete_checkpoint))
                      for name, beams in (("px4", raw), ("lidar_heading", corrected)))
        reference_messages, _ = read_capture(run / "poses.jsonl", 0, end)
        reference_poses = gazebo_poses(reference_messages)
        reference_beams = output / "gazebo_reference" / "beams.csv"
        project(reference_poses, [s for s in scans if timestamp_ns(s) in accepted], reference_beams,
                steady_poses=not include_turn_scans)
        common = accepted & set(scan_times(reference_beams, end))
        builds.append(("gazebo_reference", *replay_map(reference_beams, reference_poses, checkpoints, common,
                                                       incomplete_checkpoint=incomplete_checkpoint)))
    truth = read_trajectory(run / "poses.jsonl", complete_lines_only=True)
    room, obstacles = read_room(world)
    report = dict(launch_origin_enu_m=origin, include_turn_scans=include_turn_scans,
                  mapping_scan_interval_s=MAP_SCAN_INTERVAL_NS / 1e9,
                  heading_corrected_poses=len(offsets), estimated_scans=len(accepted),
                  maps=[score_map(output / name, name, history, decisions, truth, room, obstacles,
                                  east_boundary_m=east_boundary_m)
                        for name, history, decisions in builds])
    if east_boundary_m is not None:
        report["east_sector_start_m"] = east_boundary_m
    report["source_flight_passed"] = flight["passed"]
    if reuse_beams:
        report["beam_source"] = str(reuse_beams)
    else:
        report["ground_truth_comparison_scans"] = len(common)
    if register_grid:
        report["resolve_face_ties"] = resolve_face_ties
        report["track_surface_patches"] = track_surface_patches
        report["grid_registration"] = dict(scans=len(shifts),
                                           max_translation_m=max((math.hypot(*s) for s in shifts), default=0.0))
    (output / "report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    for result in report["maps"]:
        for d in result["checkpoints"]:
            print(result["pose_source"], d["checkpoint"], d["scans"], d["confirmed_reference_free"],
                  len(d["occupied_ever_marked_free"]), len(d["outside_ever_marked_free"]), d["outcome"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--world", required=True, type=Path)
    parser.add_argument("--include-turn-scans", action="store_true",
                        help="include rotating scans that have a LiDAR wall heading")
    parser.add_argument("--register-grid", action="store_true",
                        help="also score bounded translation corrections from planar scan returns")
    parser.add_argument("--resolve-face-ties", action="store_true",
                        help="assign ambiguous grid-face returns using the local scan surface normal")
    parser.add_argument("--track-surface-patches", action="store_true",
                        help="assign edge and grazing returns using face tiles supported by earlier scans")
    parser.add_argument("--reuse-beams", type=Path, help="score grid registration using an earlier replay's beams")
    parser.add_argument("--east-sector-start", type=float, help="score coverage east of this grid boundary in meters")
    parser.add_argument("--allow-incomplete", action="store_true",
                        help="score coverage through an interrupted turn without a final route proposal")
    parser.add_argument("--origin-enu", nargs=3, type=float, default=(1.25, 1.25, 0.0),
                        metavar=("EAST", "NORTH", "UP"), help="nominal launch position for the room grid")
    args = parser.parse_args()
    if not all(map(math.isfinite, args.origin_enu)):
        parser.error("launch position must be finite")
    if args.reuse_beams and not args.register_grid:
        parser.error("--reuse-beams requires --register-grid")
    if args.resolve_face_ties and not args.register_grid:
        parser.error("--resolve-face-ties requires --register-grid")
    if args.track_surface_patches and not args.register_grid:
        parser.error("--track-surface-patches requires --register-grid")
    if args.east_sector_start is not None and not math.isfinite(args.east_sector_start):
        parser.error("the east sector boundary must be finite")
    compare(args.run, args.output, args.world, tuple(args.origin_enu), include_turn_scans=args.include_turn_scans,
            register_grid=args.register_grid, reuse_beams=args.reuse_beams, east_boundary_m=args.east_sector_start,
            allow_incomplete=args.allow_incomplete, resolve_face_ties=args.resolve_face_ties,
            track_surface_patches=args.track_surface_patches)
