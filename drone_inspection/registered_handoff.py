"""Build one simulated flight's planner snapshot from pre-handoff LiDAR and PX4 telemetry."""

import argparse
import csv
import json
from collections import Counter
from itertools import pairwise
from pathlib import Path

from .frontier_3d import landing_cells, swept_cells, remaining_route_budget
from .vertical_trial import ROUTE_BUDGET_M
from .gps_free_map import (
    ENVELOPE_RADIUS_M, MAP_SCAN_INTERVAL_NS, RANGE_AWARE_MIN_SCANS, ReplayState, register_beams, replay_map,
)
from .lidar_heading import corrected_beams, corrections
from .lidar_views import SampledLidarView, recent_ray_channels
from .planned_leg import FREE_INTERIOR_MARGIN_M, first_leg, read_capture
from .px4_pose_trial import heading, project
from .replay import MAX_SKEW_NS, timestamp_ns
from .voxel_coverage import scan_evidence
from .verification_views import CombinedVerificationView


def leg_envelope_confirmed(path, free):
    """Require flight clearance and a clear descent to the nominal room floor."""
    return all(swept_cells(a, b, ENVELOPE_RADIUS_M) <= free and landing_cells(a, b, ENVELOPE_RADIUS_M) <= free
               for a, b in pairwise(path))


def route_segments(path):
    """Combine equal consecutive grid steps, keeping every turn and the selected endpoint."""
    if len(path) < 3:
        return tuple(path)
    turns = []
    for a, b, c in zip(path, path[1:], path[2:]):
        before = tuple(y - x for x, y in zip(a, b, strict=True))
        after = tuple(y - x for x, y in zip(b, c, strict=True))
        if before != after:
            turns.append(b)
    return path[0], *turns, path[-1]


def handoff_files(run, checkpoint):
    suffix = "" if checkpoint is None else f"-{checkpoint:02d}"
    return run / f"handoff_request{suffix}.json", run / f"handoff_map{suffix}.json"


def write_return_trace(beams, output, cells):
    """Record the individual rays contributing occupied evidence to selected cells."""
    fields = ("scan_time_ns", "bearing_deg", "elevation_deg", "range_m",
              "sensor_x_m", "sensor_y_m", "sensor_z_m", "endpoint_x_m", "endpoint_y_m", "endpoint_z_m",
              "surface_axis", "surface_patch", "surface_only", "grazing_candidate")
    with output.open("w", encoding="utf-8", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(("east_index", "north_index", "height_index", *fields))

        def trace(row, cell):
            if cell in cells:
                writer.writerow((*cell, *(row.get(field, "") for field in fields)))

        for _ in scan_evidence(beams, 0.8, FREE_INTERIOR_MARGIN_M, grid_faces=True, observe_return=trace):
            pass


def measured_top_targets(counts):
    """Return the cells immediately above the top faces measured by LiDAR."""
    return {(x, y, z + 1) for (axis, side, (x, y, z)), count in counts.items()
            if axis == 2 and side < 0 and z >= 0 and count >= RANGE_AWARE_MIN_SCANS}


def surface_support_exclusions(snapshot, *, include_ever_free=False):
    """Keep confirmed-free history from becoming occupied-face support in a static map."""
    cells = set(map(tuple, snapshot.get("free", ())))
    if include_ever_free:
        cells.update(map(tuple, snapshot.get("ever_free", ())))
    return cells


def build_snapshot(run, scratch, checkpoint=None, *, map_dir=None, range_aware=None, scan_file=None,
                   neighboring_tiles=None, use_heading_prior=None, grazing_surfaces=None, repair_grazing=None,
                   repair_walls=None, reconfirm_conflicts=None, global_view_planner=None,
                   surface_normal_consistency=None, ever_free_surface_exclusion=None, stable_verification=None):
    request_file, _ = handoff_files(run, checkpoint)
    request = json.loads(request_file.read_text(encoding="utf-8"))
    if neighboring_tiles is None:
        neighboring_tiles = request.get("neighboring_tiles", False)
    if use_heading_prior is None:
        use_heading_prior = request.get("use_heading_prior", False)
    if range_aware is None:
        range_aware = request.get("range_aware_returns", False) or neighboring_tiles
    if repair_grazing is None:
        repair_grazing = grazing_surfaces is None and request.get("repair_grazing", False)
    if repair_walls is None:
        repair_walls = request.get("repair_walls", False)
    if reconfirm_conflicts is None:
        reconfirm_conflicts = request.get("reconfirm_conflicts", False)
    if global_view_planner is None:
        global_view_planner = request.get("global_view_planner", False)
    if surface_normal_consistency is None:
        surface_normal_consistency = request.get("surface_normal_consistency", False)
    if ever_free_surface_exclusion is None:
        ever_free_surface_exclusion = request.get("ever_free_surface_exclusion", False)
    if repair_grazing and grazing_surfaces is not None:
        raise ValueError("choose either same-flight repair or retrospective surface matching")
    full_route = request.get("full_route", False)
    if stable_verification is None:
        stable_verification = request.get("stable_verification", False)
    if stable_verification and not (global_view_planner and reconfirm_conflicts and full_route):
        raise ValueError("stable verification requires full-route global planning and conflict reconfirmation")
    remaining_sections = request.get("remaining_route_sections")
    handoff = request["handoff_ns"]
    poses = request["poses"]
    survey_budget = (None if remaining_sections is None else
                     remaining_route_budget(tuple(poses[-1][1]), remaining_sections, ROUTE_BUDGET_M))
    positions = {stamp: position for stamp, position, _ in poses}
    previous_snapshot = {}
    if checkpoint is not None and checkpoint > 1:
        _, previous_file = handoff_files(map_dir or run, checkpoint - 1)
        previous_snapshot = json.loads(previous_file.read_text(encoding="utf-8"))
    state = ReplayState(last_scan=previous_snapshot.get("last_scan_ns"), count=previous_snapshot.get("scans", 0),
                        ever_free={tuple(cell) for cell in previous_snapshot.get("ever_free", ())})
    for name, cells in previous_snapshot.get("scan_history", {}).items():
        getattr(state.history, name).update({tuple(cell): count for cell, count in cells})
    if reconfirm_conflicts:
        recovery = previous_snapshot.get("reconfirmation", {})
        state.clear_scans.update({tuple(cell): count for cell, count in recovery.get("clear_scans", ())})
        state.free_origins.update({tuple(cell): tuple(point) for cell, point in recovery.get("origins", ())})
        state.diverse_free.update(map(tuple, recovery.get("diverse", ())))
        state.firm_clear_scans.update({tuple(cell): count for cell, count in
                                       recovery.get("firm_clear_scans", recovery.get("clear_scans", ()))})
        state.firm_free_origins.update({tuple(cell): tuple(point) for cell, point in
                                        recovery.get("firm_origins", recovery.get("origins", ()))})
        state.firm_diverse_free.update(map(tuple, recovery.get("firm_diverse", recovery.get("diverse", ()))))
    patch_counts = Counter({(axis, side, tuple(cell)): count
                            for axis, side, cell, count in previous_snapshot.get("surface_counts", ())})
    top_support = None
    if repair_grazing:
        top_support = Counter({tuple(cell): count for cell, count in previous_snapshot.get("top_support", ())})
        state.grazing_returns.update({(tuple(cell), tuple(map(tuple, faces))): count for cell, faces, count in
                                      previous_snapshot.get("pending_grazing_returns", ())})
    if repair_walls:
        for cell, options, count in previous_snapshot.get("pending_wall_returns", ()):
            faces = tuple(tuple((axis, side, tuple(tile)) for axis, side, tile in ray) for ray in options)
            state.wall_returns[tuple(cell), faces] = count
    captures, offset = read_capture(scan_file or run / "scans.jsonl", previous_snapshot.get("scan_file_offset", 0),
                                    handoff - MAX_SKEW_NS)
    scans = []
    previous = previous_snapshot.get("last_projected_scan_ns", request["climb_start_ns"] - MAP_SCAN_INTERVAL_NS)
    for message in captures:
        stamp = timestamp_ns(message)
        if stamp - previous >= MAP_SCAN_INTERVAL_NS and stamp in positions:
            scans.append(message)
            previous = stamp
    if not scans:
        return {"outcome": "no_paired_scans"}

    raw = scratch / "handoff_beams.csv"
    corrected = scratch / "handoff_heading_beams.csv"
    registered = scratch / "handoff_registered_beams.csv"
    project(poses, scans, raw, steady_poses=False)
    heading_prior = previous_snapshot.get("mapping_heading")
    offsets = dict(corrections(raw, handoff, use_prior=use_heading_prior, prior=heading_prior))
    if offsets:
        latest = max(offsets)
        heading_prior = latest, offsets[latest]
    corrected_beams(raw, corrected, offsets, positions)
    # Each selected scan was paired with a pose at exactly its timestamp.
    accepted = set(offsets)
    register_beams(corrected, registered, accepted, resolve_face_ties=True, track_surface_patches=True,
                   patch_counts=patch_counts, pair_floor_height=True, range_aware=range_aware,
                   neighboring_tiles=neighboring_tiles, grazing_surfaces=grazing_surfaces, top_support=top_support,
                   excluded_surface_cells=surface_support_exclusions(previous_snapshot,
                                                include_ever_free=ever_free_surface_exclusion)
                   if reconfirm_conflicts else (),
                   minimum_wall_incidence=0.18 if reconfirm_conflicts else 0.25,
                   guard_depth_edges=reconfirm_conflicts, surface_normal_consistency=surface_normal_consistency)
    view_model = None
    verification_model = None
    verification_refine = None
    combined_view = None
    available_channels = None
    if global_view_planner:
        yaw = heading(poses[-1][2]) + (heading_prior[1] if heading_prior else 0)
        available_channels = recent_ray_channels(raw, accepted)
        sensor_view = SampledLidarView(yaw, FREE_INTERIOR_MARGIN_M, available_channels=available_channels)
        view_model = sensor_view.visible
        verification_model = sensor_view.verification_visible if reconfirm_conflicts else None
        if stable_verification:
            combined_view = CombinedVerificationView(yaw, FREE_INTERIOR_MARGIN_M,
                                                      available_channels=available_channels)
            verification_model = combined_view.quick_visible
            verification_refine = combined_view.verification_visible
    _, decisions = replay_map(registered, poses, [("live_handoff", handoff)], accepted, require_clear_descent=True,
                              state=state, excluded_goals={tuple(p) for p in request.get("visited_goals", ())},
                              propose_route=request.get("propose_route", True),
                              reobserve_conflicts=request.get("reobserve_conflicts", False),
                              fallback_reobserve_conflicts=full_route,
                              surface_targets=measured_top_targets(patch_counts) if neighboring_tiles else (),
                              top_support=top_support, wall_support=patch_counts if repair_walls else None,
                              reconfirm_conflicts=reconfirm_conflicts, survey_view_model=view_model,
                              survey_state=previous_snapshot, survey_budget_m=survey_budget,
                              verification_view_model=verification_model,
                              verification_refine_model=verification_refine, early_verification=stable_verification)
    decision, free, blocked, ever_free = decisions[0]
    candidate = decision["candidate_waypoints_m"]
    path = route_segments(candidate) if full_route else first_leg(candidate)
    if path and not leg_envelope_confirmed(path, free):
        decision["outcome"] = "flight_or_landing_envelope_unconfirmed"
    if repair_grazing:
        decision.update(repair_grazing=True, top_support=sorted(top_support.items()),
                        pending_grazing_returns=[(cell, faces, count)
                                                 for (cell, faces), count in sorted(state.grazing_returns.items())])
    if repair_walls:
        decision.update(repair_walls=True, pending_wall_returns=[(cell, options, count)
                        for (cell, options), count in sorted(state.wall_returns.items())])
    if reconfirm_conflicts:
        decision.update(reconfirm_conflicts=True,
                        reconfirmation=dict(clear_scans=sorted(state.clear_scans.items()),
                                            origins=sorted(state.free_origins.items()),
                                            diverse=sorted(state.diverse_free),
                                            firm_clear_scans=sorted(state.firm_clear_scans.items()),
                                            firm_origins=sorted(state.firm_free_origins.items()),
                                            firm_diverse=sorted(state.firm_diverse_free)))
    if global_view_planner:
        decision["global_view_planner"] = True
        decision["view_available_channels"] = (None if available_channels is None else
                                                sorted(available_channels))
    if stable_verification:
        decision["verification_pose_samples"] = dict(position_component_m=.05, attitude_component_deg=.25,
                                                    combined_samples=729, refined_candidate_poses=combined_view.refined_poses)
    return dict(decision, path_m=path, free=sorted(free), blocked=sorted(blocked), ever_free=sorted(ever_free),
                surface_normal_consistency=surface_normal_consistency,
                ever_free_surface_exclusion=ever_free_surface_exclusion,
                stable_verification=stable_verification,
                range_aware_returns=range_aware, neighboring_tiles=neighboring_tiles, full_route=full_route,
                mapping_heading=heading_prior,
                last_scan_ns=state.last_scan, last_projected_scan_ns=previous, scan_file_offset=offset,
                scan_history={name: sorted(getattr(state.history, name).items())
                              for name in ("free", "returns", "confirmations")},
                surface_counts=[(axis, side, cell, count) for (axis, side, cell), count in sorted(patch_counts.items())])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("scratch", type=Path)
    parser.add_argument("--checkpoint", type=int)
    parser.add_argument("--scan-file", type=Path, help="read the live Linux scan capture")
    parser.add_argument("--map-dir", type=Path, help="write replay maps separately from the recorded flight")
    parser.add_argument("--range-aware", action="store_true", default=None,
                        help="test range-dependent surface matching in replay")
    parser.add_argument("--neighboring-tiles", action="store_true", default=None,
                        help="test association to measured coplanar tiles adjacent to the return")
    parser.add_argument("--trace-returns", type=Path,
                        help="trace rays assigned to blocked cells in the given focus map")
    parser.add_argument("--surface-normal-consistency", action="store_true", default=None,
                        help="test vetoing historical patches that contradict a supported current normal")
    parser.add_argument("--ever-free-surface-exclusion", action="store_true", default=None,
                        help="test excluding all previously confirmed free cells from occupied-surface support")
    parser.add_argument("--stable-verification", action="store_true", default=None,
                        help="test combined-pose verification with capped early exploration detours")
    grazing = parser.add_mutually_exclusive_group()
    grazing.add_argument("--grazing-surface-map", type=Path,
                         help="use measured surfaces from this map when attributing grazing returns in offline replay")
    grazing.add_argument("--repair-grazing", action="store_true", default=None,
                         help="replay same-flight grazing return repair using only scans through each handoff")
    parser.add_argument("--repair-wall-returns", action="store_true", default=None,
                        help="replay ambiguous wall returns using measured surfaces through each handoff")
    parser.add_argument("--reconfirm-conflicts", action="store_true", default=None,
                        help="require sustained free observations from separated views to resolve old conflicts")
    parser.add_argument("--global-view-planner", action="store_true", default=None,
                        help="select distant survey goals using calibrated LiDAR rays and fly bounded route sections")
    args = parser.parse_args()
    if (args.range_aware or args.neighboring_tiles or args.grazing_surface_map or args.repair_grazing
        or args.repair_wall_returns or args.reconfirm_conflicts or args.global_view_planner
        or args.surface_normal_consistency or args.ever_free_surface_exclusion or args.stable_verification) and (
        args.map_dir is None or args.map_dir.resolve() == args.run.resolve()
    ):
        parser.error("use a separate --map-dir for a surface-matching replay")
    map_dir = args.map_dir or args.run
    map_dir.mkdir(parents=True, exist_ok=True)
    _, output = handoff_files(map_dir, args.checkpoint)
    grazing_surfaces = None
    if args.grazing_surface_map is not None:
        surface_map = json.loads(args.grazing_surface_map.read_text(encoding="utf-8"))
        grazing_surfaces = {(axis, side, tuple(cell)): count
                            for axis, side, cell, count in surface_map["surface_counts"]}
    snapshot = build_snapshot(args.run, args.scratch, args.checkpoint, map_dir=map_dir,
                              range_aware=True if args.range_aware or args.neighboring_tiles else None,
                              scan_file=args.scan_file, neighboring_tiles=args.neighboring_tiles,
                              grazing_surfaces=grazing_surfaces, repair_grazing=args.repair_grazing,
                              repair_walls=args.repair_wall_returns, reconfirm_conflicts=args.reconfirm_conflicts,
                              global_view_planner=args.global_view_planner,
                              surface_normal_consistency=args.surface_normal_consistency,
                              ever_free_surface_exclusion=args.ever_free_surface_exclusion,
                              stable_verification=args.stable_verification)
    output.write_text(json.dumps(snapshot, indent=2) + "\n", encoding="utf-8")
    if args.trace_returns and "free" in snapshot:
        focus = json.loads(args.trace_returns.read_text(encoding="utf-8"))
        free_counts = {tuple(cell): n for cell, n in focus["scan_history"]["free"]}
        targets = {tuple(cell) for cell in focus["blocked"] if free_counts.get(tuple(cell), 0) >= 3}
        trace = output.with_name(output.name.replace("handoff_map", "return_trace").replace(".json", ".csv"))
        write_return_trace(args.scratch / "handoff_registered_beams.csv", trace, targets)
