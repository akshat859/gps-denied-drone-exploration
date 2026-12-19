"""Replay Gazebo scans with recorded PX4 EKF poses and score against room truth."""

import argparse
import csv
import json
import math
from bisect import bisect_right
from itertools import groupby
from pathlib import Path
from statistics import mean

from .conflict_trial import MAX_HANDOFF_SCAN_AGE_NS
from .lidar_heading import corrected_beams, corrections
from .planned_leg import mapping_evidence
from .pose_error_trial import evaluate, recorded_legs
from .replay import MAX_SKEW_NS, MODEL, read_messages, replay, timestamp_ns

# Rotation from north/east/down to east/north/up. PX4 attitude uses a
# forward/right/down body frame while the Gazebo LiDAR uses forward/left/up.
NED_TO_ENU = (0.0, math.sqrt(0.5), math.sqrt(0.5), 0.0)
FLU_TO_FRD = (0.0, 1.0, 0.0, 0.0)


def multiply(a, b):
    w, x, y, z = a
    v, i, j, k = b
    return (w*v - x*i - y*j - z*k, w*i + x*v + y*k - z*j,
            w*j - x*k + y*v + z*i, w*k + x*j - y*i + z*v)


def px4_orientation(attitude):
    return multiply(multiply(NED_TO_ENU, attitude), FLU_TO_FRD)


def heading(q):
    w, x, y, z = q
    return math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))


def angle_difference(a, b):
    return math.remainder(a - b, 2 * math.pi)


def with_heading(q, yaw):
    """Set heading by rotating about world up while preserving body tilt."""
    delta = angle_difference(yaw, heading(q)) / 2
    return multiply((math.cos(delta), 0, 0, math.sin(delta)), q)


def yaw_offset(pairs, start_ns):
    errors = [angle_difference(heading(ref_q), heading(q)) for t, _, q, _, ref_q in pairs
              if start_ns - 18_000_000_000 <= t < start_ns - 16_000_000_000]
    return math.atan2(sum(map(math.sin, errors)), sum(map(math.cos, errors)))


def px4_poses(log):
    local = log.get_dataset("vehicle_local_position").data
    attitude = log.get_dataset("vehicle_attitude").data
    attitude_times = [int(t) * 1000 for t in attitude["timestamp"]]
    poses = []
    for i, t in enumerate(local["timestamp"]):
        if not (local["xy_valid"][i] and local["z_valid"][i]):
            continue
        stamp = int(t) * 1000
        j = bisect_right(attitude_times, stamp) - 1
        if j < 0 or stamp - attitude_times[j] > MAX_SKEW_NS:
            continue
        position = tuple(float(local[axis][i]) * sign for axis, sign in (("y", 1), ("x", 1), ("z", -1)))
        q = px4_orientation(tuple(float(attitude[f"q[{k}]"][j]) for k in range(4)))
        norm = math.hypot(*q)
        if all(map(math.isfinite, (*position, *q))) and norm > 0:
            poses.append((stamp, position, tuple(v / norm for v in q)))
    return poses


def gazebo_poses(messages):
    return [(timestamp_ns(message), tuple(float(model.get("position", {}).get(axis, 0)) for axis in "xyz"),
             tuple(float(model["orientation"].get(axis, 0)) for axis in "wxyz"))
            for message in messages for model in message["pose"] if model.get("name") == MODEL]


def aligned_poses(estimated, truth, start_ns):
    """Use a single translation alignment over the opening hover before flight."""
    times = [pose[0] for pose in truth]
    pairs = []
    for time, position, q in estimated:
        j = bisect_right(times, time) - 1
        if j >= 0 and time - times[j] <= MAX_SKEW_NS:
            pairs.append((time, position, q, truth[j][1], truth[j][2]))
    calibration = [(position, reference) for t, position, _, reference, _ in pairs
                   if start_ns - 18_000_000_000 <= t < start_ns - 16_000_000_000]
    if not calibration:
        raise ValueError("opening hover has no paired positions for frame alignment")
    offset = tuple(mean(ref[axis] - est[axis] for est, ref in calibration) for axis in range(3))
    return ([(t, tuple(p + o for p, o in zip(position, offset, strict=True)), q) for t, position, q in estimated],
            pairs, offset, len(calibration))


def pose_messages(poses):
    return [{"header": {"stamp": {"sec": stamp // 1_000_000_000, "nsec": stamp % 1_000_000_000}},
             "pose": [{"name": MODEL, "position": dict(zip("xyz", position, strict=True)),
                       "orientation": dict(zip("wxyz", q, strict=True))}]} for stamp, position, q in poses]


def scan_times(beams, through_ns):
    """Collect airborne projected scan times without recomputing voxel evidence."""
    with beams.open(encoding="utf-8", newline="") as file:
        for stamp, rows in groupby(csv.DictReader(file), lambda row: int(row["scan_time_ns"])):
            if stamp > through_ns:
                break
            if float(next(rows)["sensor_z_m"]) >= 0.8:
                yield stamp


def component_poses(estimated, truth, component):
    times = [pose[0] for pose in truth]
    for time, position, q in estimated:
        j = bisect_right(times, time) - 1
        if j < 0 or time - times[j] > MAX_SKEW_NS:
            continue
        _, ref_position, ref_q = truth[j]
        if component == "position":
            yield time, position, ref_q
        elif component == "heading":
            yield time, ref_position, with_heading(ref_q, heading(q))
        else:
            yield time, ref_position, with_heading(q, heading(ref_q))


def project(poses, scans, beams, *, steady_poses=True):
    return replay(pose_messages(poses), scans, beams, require_multielevation=True,
                  filter_self_returns=True, omit_diagonal_channels=True,
                  ogre2_pixel_centers=True, steady_poses=steady_poses)


def translated_estimates(poses, translations, *, lidar_horizontal=False):
    times = sorted(translations)
    for t, position, _ in poses:
        i = bisect_right(times, t - MAX_SKEW_NS) - 1
        if lidar_horizontal and (i < 0 or t - times[i] > MAX_HANDOFF_SCAN_AGE_NS):
            continue
        if i >= 0 and t - times[i] <= MAX_HANDOFF_SCAN_AGE_NS:
            correction = translations[times[i]]
            position = (correction[0], correction[1], position[2] + correction[2]) if lidar_horizontal else tuple(
                value + shift for value, shift in zip(position, correction, strict=True))
        yield t, position


def score_horizontal_fixes(fixes, truth, start, end):
    times = [t for t, _ in truth]
    errors = []
    accepted = []
    for t, fix in sorted(fixes.items()):
        i = bisect_right(times, t) - 1
        if start <= t <= end and i >= 0 and t - times[i] <= MAX_SKEW_NS:
            errors.append(math.dist(fix[:2], truth[i][1][:2]))
            accepted.append(t)
    if not errors:
        raise ValueError("no horizontal LiDAR fixes paired with ground truth")
    gaps = [b - a for a, b in zip(accepted, accepted[1:])]
    return {"scored_horizontal_fixes": len(errors), "horizontal_rmse_m": math.sqrt(mean(e*e for e in errors)),
            "maximum_horizontal_error_m": max(errors), "maximum_horizontal_fix_gap_s": max(gaps, default=0) / 1e9,
            "horizontal_fixes_over_0_15_m": sum(e > .15 for e in errors)}


def component_trial(run, world, output, case):
    from pyulog import ULog

    legs = recorded_legs(run)
    log = ULog(str(run / "flight.ulg"), ["vehicle_local_position", "vehicle_attitude"])
    truth = gazebo_poses(read_messages(run / "poses.jsonl"))
    start, end = legs[0]["handoff_ns"], legs[-1]["scan_end_ns"]
    estimated, pairs, _, _ = aligned_poses(px4_poses(log), truth, start)
    correction = yaw_offset(pairs, start)
    translations = {}
    lidar_horizontal = case in ("lidar-horizontal", "lidar-plane-tracking")
    corrected = lidar_horizontal or case in ("lidar-heading", "lidar-registration")
    reference_beams = run / "beams.csv"
    cutoff = end - MAX_SKEW_NS
    beams = output / case / "beams.csv"
    scans = [s for s in read_messages(run / "scans.jsonl") if timestamp_ns(s) <= cutoff]
    if case == "initial-heading":
        poses = [(t, p, with_heading(q, heading(q) + correction)) for t, p, q in estimated]
    elif corrected:
        source = output / "uncorrected" / "beams.csv"
        project(estimated, scans, source)
        offsets = dict(corrections(source, cutoff))
        # Pair to the same estimator samples. Preserve the original scan filter by
        # correcting the already projected rays, rather than re-filtering attitude.
        translations = corrected_beams(source, beams, offsets, {t: p for t, p, _ in estimated},
                                       align_translation=case != "lidar-heading", lidar_horizontal=lidar_horizontal,
                                       match_surfaces=case == "lidar-plane-tracking")
        poses = estimated
    else:
        poses = list(component_poses(estimated, truth, case))
    ground_truth = [(t, p) for t, p, _ in truth]
    estimate = list(translated_estimates(poses, translations, lidar_horizontal=lidar_horizontal))
    if not corrected:
        project(poses, scans, beams)
    accepted = set(scan_times(beams, cutoff)) & set(scan_times(reference_beams, cutoff))
    result = evaluate(legs, ground_truth, estimate,
                      (scan for scan in mapping_evidence(beams) if scan[0] in accepted), world)
    result.update(case=case, matched_scans=len(accepted))
    if case == "initial-heading":
        result["initial_heading_correction_deg"] = math.degrees(correction)
    if corrected:
        result["scan_heading_corrections"] = len(offsets)
    if translations:
        result["scan_translation_corrections"] = len(translations)
    if lidar_horizontal:
        result.update(score_horizontal_fixes(translations, ground_truth, start, end))
        with (beams.parent / "horizontal_fixes.csv").open("w", encoding="utf-8", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(("scan_time_ns", "east_m", "north_m"))
            writer.writerows((t, *fix[:2]) for t, fix in sorted(translations.items()))
    (beams.parent / "report.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({k: v for k, v in result.items() if k != "handoffs"}))


def compare(run, world, output):
    from pyulog import ULog

    legs = recorded_legs(run)
    output.mkdir(parents=True, exist_ok=True)
    log = ULog(str(run / "flight.ulg"), ["vehicle_local_position", "vehicle_attitude"])
    truth = gazebo_poses(read_messages(run / "poses.jsonl"))
    start, end = legs[0]["handoff_ns"], legs[-1]["scan_end_ns"]
    estimated, pairs, offset, calibration_count = aligned_poses(px4_poses(log), truth, start)
    positions, altitudes, yaw = [], [], []
    for t, position, q, reference, reference_q in pairs:
        if start <= t <= end:
            error = tuple(p + o - r for p, o, r in zip(position, offset, reference, strict=True))
            positions.append(math.hypot(*error))
            altitudes.append(abs(error[2]))
            yaw.append(abs(math.degrees(angle_difference(heading(q), heading(reference_q)))))
    if not positions:
        raise ValueError("no paired PX4 and Gazebo poses during evaluation")
    scans = read_messages(run / "scans.jsonl")
    beams = output / "beams.csv"
    projected, total, skew, _ = project(estimated, scans, beams)
    result = evaluate(legs, [(t, p) for t, p, _ in truth], [(t, p) for t, p, _ in estimated],
                      mapping_evidence(beams), world)
    reference_beams = run / "beams.csv"
    cutoff = end - MAX_SKEW_NS
    common_times = set(scan_times(beams, cutoff)) & set(scan_times(reference_beams, cutoff))
    ground_truth = [(t, p) for t, p, _ in truth]
    baseline = evaluate(legs, ground_truth, ground_truth,
                        (scan for scan in mapping_evidence(reference_beams) if scan[0] in common_times), world)
    matched_estimate = evaluate(legs, ground_truth, [(t, p) for t, p, _ in estimated],
                                (scan for scan in mapping_evidence(beams) if scan[0] in common_times), world)
    result.update(alignment_enu_m=offset, alignment_samples=calibration_count, evaluated_pose_pairs=len(positions),
                  position_rmse_m=math.sqrt(mean(e*e for e in positions)), maximum_position_error_m=max(positions),
                  altitude_rmse_m=math.sqrt(mean(e*e for e in altitudes)), maximum_altitude_error_m=max(altitudes),
                  heading_rmse_deg=math.sqrt(mean(e*e for e in yaw)), maximum_heading_error_deg=max(yaw),
                  projected_scans=projected, capture_scans=total, maximum_projection_skew_ms=skew,
                  common_airborne_scans=len(common_times), matched_scan_ground_truth=baseline,
                  matched_scan_estimate=matched_estimate)
    (output / "report.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--world", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--component", choices=("position", "heading", "tilt", "initial-heading", "lidar-heading",
                                                "lidar-registration", "lidar-horizontal", "lidar-plane-tracking"))
    args = parser.parse_args()
    if args.component:
        component_trial(args.run, args.world, args.output, args.component)
    else:
        compare(args.run, args.world, args.output)
