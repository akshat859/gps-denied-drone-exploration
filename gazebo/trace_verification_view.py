"""Compare a saved predicted view with the actual last-handoff ray evidence."""
import argparse
import csv
import json
import math
import sys
from collections import Counter
from pathlib import Path
from tempfile import TemporaryDirectory

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from drone_inspection.lidar_views import SampledLidarView
from drone_inspection.planned_leg import FREE_INTERIOR_MARGIN_M
from drone_inspection.px4_pose_trial import heading
from drone_inspection.registered_handoff import build_snapshot
from drone_inspection.replay import LIDAR_OFFSET
from drone_inspection.self_returns import ray_interval
from drone_inspection.stage1 import grid_cells_along
from drone_inspection.voxel_coverage import FACE_TOLERANCE_M, ray_evidence, scan_evidence


def predicted_channels(model, position, cell, free):
    """Enumerate channels using the saved predictor's exact eligibility rules."""
    origin = (position[0] + LIDAR_OFFSET[0] * model.cos_heading,
              position[1] + LIDAR_OFFSET[0] * model.sin_heading,
              position[2] + LIDAR_OFFSET[2])
    center = tuple((i + .5) * .5 for i in cell)
    dx, dy, dz = (a - b for a, b in zip(center, origin))
    column = round((math.degrees(math.atan2(dy, dx) - model.heading) + 180) / 3) % 120
    row = round(math.degrees(math.atan2(dz, math.hypot(dx, dy))) / 15)
    bounds = (tuple(i * .5 + model.margin for i in cell),
              tuple((i + 1) * .5 - model.margin for i in cell))
    channels = []
    for elevation in range(max(-5, row - 1), min(5, row + 1) + 1):
        for bearing in range(column - 2, column + 3):
            direction = model.direction(elevation, bearing)
            if direction is None:
                continue
            interval = ray_interval(origin, direction, bounds)
            if interval is None or interval[1] <= 0 or max(0, interval[0]) >= 5:
                continue
            distance = (max(0, interval[0]) + min(5, interval[1])) / 2
            endpoint = tuple(o + distance * d for o, d in zip(origin, direction))
            if not grid_cells_along(origin, endpoint) - {cell} <= free:
                continue
            clear = True
            for neighbor in (bearing - 1, bearing + 1):
                adjacent = model.direction(elevation, neighbor)
                if adjacent is None:
                    continue
                endpoint = tuple(o + (distance + FACE_TOLERANCE_M) * d for o, d in zip(origin, adjacent))
                if not grid_cells_along(origin, endpoint) - {cell} <= free:
                    clear = False
                    break
            if clear:
                channels.append((elevation, bearing % 120))
    assert bool(channels) == (cell in model.verification_visible(position, {cell}, free, 5, LIDAR_OFFSET[2]))
    return channels


def analyze(run, selection, arrival, cell, output):
    output.mkdir(parents=True, exist_ok=False)
    chosen = json.loads((run / f"handoff_map-{selection:02d}.json").read_text())
    goal = chosen["survey_goal_m"]
    predictions = []
    channels = set()
    for checkpoint in (selection, arrival - 1, arrival):
        snap = json.loads((run / f"handoff_map-{checkpoint:02d}.json").read_text())
        request = json.loads((run / f"handoff_request-{checkpoint:02d}.json").read_text())
        yaw = heading(request["poses"][-1][2]) + snap["mapping_heading"][1]
        model = SampledLidarView(yaw, FREE_INTERIOR_MARGIN_M, available_channels=snap["view_available_channels"])
        free = set(map(tuple, snap["free"])) - set(map(tuple, snap["blocked"]))
        eligible = predicted_channels(model, goal, cell, free)
        channels.update(eligible)
        predictions.append(dict(checkpoint=checkpoint, heading_rad=yaw, nominal_goal_channels=eligible,
                                nominal_goal_visible=bool(eligible)))
    with TemporaryDirectory(prefix="inspection-view-trace-") as scratch_name:
        scratch = Path(scratch_name)
        snap = build_snapshot(run, scratch, arrival)
        original = json.loads((run / f"handoff_map-{arrival:02d}.json").read_text())
        for key in ("free", "blocked", "ever_free", "scan_history", "reconfirmation"):
            assert json.loads(json.dumps(snap[key])) == original[key], key
        evidence = [(stamp, cell in free, cell in hits) for stamp, free, hits in
                    scan_evidence(scratch / "handoff_registered_beams.csv", .8, FREE_INTERIOR_MARGIN_M, grid_faces=True)]
        rows = []
        for row in csv.DictReader((scratch / "handoff_registered_beams.csv").open()):
            key = round(float(row["elevation_deg"]) / 15), round((float(row["bearing_deg"]) + 180) / 3) % 120
            if key not in channels:
                continue
            start = tuple(float(row[f"sensor_{a}_m"]) for a in "xyz")
            end = tuple(float(row[f"endpoint_{a}_m"]) for a in "xyz")
            axis, patch, limit = row.get("surface_axis"), row.get("surface_patch"), row.get("free_range_m")
            if patch:
                a, i, j, k = map(int, patch.split("/"))
                patch = a, (i, j, k)
            kwargs = dict(face_axis=int(axis) if axis else None, surface_patch=patch or None)
            unguarded, occupied = ray_evidence(start, end, row["hit"] == "1", FREE_INTERIOR_MARGIN_M, True, **kwargs)
            guarded, _ = ray_evidence(start, end, row["hit"] == "1", FREE_INTERIOR_MARGIN_M, True,
                                      free_range_m=float(limit) if limit else None, **kwargs)
            vehicle = (start[0], start[1], start[2] - LIDAR_OFFSET[2])
            # Horizontal sensor offset and registration can change this proxy;
            # it is descriptive only, not a scored vehicle-position measurement.
            row.update(channel=str(key), target_before_depth_guard=cell in unguarded,
                       target_after_depth_guard=cell in guarded,
                       grazing_suppressed=bool(row.get("grazing_candidate")),
                       sensor_origin_distance_to_goal_proxy_m=math.dist(vehicle, goal))
            rows.append(row)
        with (output / "predicted-channel-rays.csv").open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]) if rows else ["channel"])
            writer.writeheader()
            writer.writerows(rows)
    result = dict(scoring_only=True, run=str(run), selection_checkpoint=selection, arrival_checkpoint=arrival,
                  target=cell, goal_m=goal, classifications_reproduced_exactly=True,
                  predictions=predictions, examined_channels=sorted(channels),
                  last_handoff_accepted_scans=len(evidence),
                  target_free_scans=sum(f for _, f, _ in evidence), target_hit_scans=sum(h for _, _, h in evidence),
                  examined_channel_rays=len(rows),
                  channel_rays_crossing_target_before_depth_guard=sum(r["target_before_depth_guard"] for r in rows),
                  channel_rays_crossing_target_after_depth_guard=sum(r["target_after_depth_guard"] for r in rows),
                  channel_grazing_suppressions=sum(r["grazing_suppressed"] for r in rows),
                  free_scan_timestamps_ns=[t for t, f, _ in evidence if f],
                  note="Per-ray counts are not per-scan counts. Only the original scan_evidence output is counted as observed free evidence.")
    (output / "view-trace.json").write_text(json.dumps(result, indent=2) + "\n")
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("selection", type=int)
    parser.add_argument("arrival", type=int)
    parser.add_argument("--cell", type=int, nargs=3, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(analyze(args.run, args.selection, args.arrival, tuple(args.cell), args.output), indent=2))
