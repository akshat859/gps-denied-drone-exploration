"""Score causal horizontal position predictions between accepted LiDAR fixes."""

import argparse
import csv
import json
import math
from bisect import bisect_left, bisect_right
from itertools import pairwise
from pathlib import Path
from statistics import mean, median

from .clearance import read_trajectory
from .conflict_trial import MAX_HANDOFF_SCAN_AGE_NS
from .pose_error_trial import recorded_legs
from .px4_pose_trial import multiply, px4_orientation
from .replay import MAX_SKEW_NS, rotate
from .vertical_trial import TRACKING_RESERVE_M

NS_PER_SECOND = 1_000_000_000


def add_steps(position, velocity, acceleration, seconds):
    return (tuple(p + v*seconds + .5*a*seconds**2 for p, v, a in zip(position, velocity, acceleration, strict=True)),
            tuple(v + a*seconds for v, a in zip(velocity, acceleration, strict=True)))


def advance_attitude(q, rates, seconds):
    speed = math.hypot(*rates)
    half_angle = .5 * speed * seconds
    factor = math.sin(half_angle) / speed if speed else .5 * seconds
    return multiply(q, (math.cos(half_angle), *(r * factor for r in rates)))


def lidar_velocity(fixes, index):
    stamp, _ = fixes[index]
    recent = fixes[max(0, index - 5):index + 1]
    # A fit across consecutive fixes reduces the effect of single-scan jitter.
    for i, (a, b) in reversed(list(enumerate(pairwise(recent)))):
        if b[0] - a[0] > MAX_HANDOFF_SCAN_AGE_NS:
            recent = recent[i + 1:]
            break
    if len(recent) < 3:
        return 0.0, 0.0
    times = [(t - stamp) / NS_PER_SECOND for t, _ in recent]
    center = mean(times)
    variance = sum((t - center)**2 for t in times)
    return tuple(sum((t - center) * p[axis] for t, (_, p) in zip(times, recent, strict=True)) / variance
                 for axis in range(2))


def inertial_inputs(log):
    imu = log.get_dataset("sensor_combined").data
    attitude = log.get_dataset("vehicle_attitude").data
    attitude_times = [int(t)*1000 for t in attitude["timestamp_sample"]]
    samples = []
    for i, stamp in enumerate(imu["timestamp"]):
        if imu["accelerometer_clipping"][i] or imu["gyro_clipping"][i]:
            continue
        gyro = tuple(float(imu[f"gyro_rad[{axis}]"][i]) for axis in range(3))
        accel = tuple(float(imu[f"accelerometer_m_s2[{axis}]"][i]) for axis in range(3))
        if all(map(math.isfinite, (*gyro, *accel))):
            samples.append((int(stamp)*1000, gyro, accel))
    # The first second of these simulator recordings is stationary. This
    # removes the fixed gyro bias without using any EKF velocity or bias state.
    if not samples:
        raise ValueError("no usable IMU samples")
    initial = [rates for t, rates, _ in samples if t - samples[0][0] < NS_PER_SECOND]
    gyro_bias = tuple(median(rates[axis] for rates in initial) for axis in range(3))

    def attitude_at(t):
        i = bisect_right(attitude_times, t) - 1
        if i < 0 or t - attitude_times[i] > MAX_SKEW_NS:
            raise ValueError(f"no recent attitude seed at {t} ns")
        q = px4_orientation(tuple(float(attitude[f"q[{axis}]"][i]) for axis in range(4)))
        return tuple(v / math.hypot(*q) for v in q)

    return samples, gyro_bias, attitude_at


def predictions(fixes, samples, gyro_bias, attitude_at, start_ns, end_ns):
    """Generate estimates using only observations at or before their timestamps."""
    timestamps = [t for t, _, _ in samples]
    for index, ((start, fix), (end, _)) in enumerate(pairwise(fixes)):
        if end - start <= MAX_HANDOFF_SCAN_AGE_NS or end <= start_ns or start >= end_ns:
            continue
        ii, jj = (bisect_right(timestamps, t) for t in (start, min(end - 1, end_ns)))
        if ii == jj or timestamps[ii] - start > MAX_SKEW_NS:
            raise ValueError("IMU samples do not cover a LiDAR gap")
        velocity = lidar_velocity(fixes, index)
        position, imu_velocity = fix, velocity
        q = attitude_at(start)
        previous = start
        for stamp, gyro, accel in samples[ii:jj]:
            if stamp - previous > MAX_SKEW_NS:
                raise ValueError("IMU time gap exceeded replay tolerance")
            dt = (stamp - previous) / NS_PER_SECOND
            rates = tuple((v - bias)*sign for v, bias, sign in zip(gyro, gyro_bias, (1, -1, -1), strict=True))
            q = advance_attitude(q, rates, dt)
            a = rotate((accel[0], -accel[1], -accel[2]), dict(zip("wxyz", q, strict=True)))[:2]
            position, imu_velocity = add_steps(position, imu_velocity, a, dt)
            previous = stamp
            if stamp >= start_ns:
                elapsed = (stamp - start) / NS_PER_SECOND
                constant_velocity = tuple(p + v*elapsed for p, v in zip(fix, velocity, strict=True))
                yield start, end, stamp, (fix, constant_velocity, position)


def error_metrics(values):
    return {"rmse_m": math.sqrt(mean(e*e for e in values)), "maximum_error_m": max(values),
            "samples_over_0_15_m": sum(e > TRACKING_RESERVE_M for e in values)}


def withhold_moving_fixes(fixes, leg):
    """Keep both endpoints of a 2.4 s dropout centered on the travel leg."""
    center = (leg["start_ns"] + leg["end_ns"]) // 2
    times = [t for t, _ in fixes]
    first = bisect_right(times, center - 1_200_000_000) - 1
    last = bisect_left(times, center + 1_200_000_000)
    if first < 0 or last >= len(fixes) or not leg["start_ns"] <= times[first] < times[last] <= leg["end_ns"]:
        raise ValueError("missing LiDAR fix around the selected movement window")
    return fixes[:first + 1] + fixes[last:], times[first], times[last]


def compare(run, fixes_file, output, *, moving_dropout=False):
    from pyulog import ULog

    legs = recorded_legs(run)
    start, end = legs[0]["handoff_ns"], legs[-1]["scan_end_ns"]
    with fixes_file.open(encoding="utf-8", newline="") as file:
        fixes = [(int(row["scan_time_ns"]), (float(row["east_m"]), float(row["north_m"])))
                 for row in csv.DictReader(file)]
    if any(b[0] <= a[0] for a, b in pairwise(fixes)):
        raise ValueError("LiDAR fixes must be in strictly increasing time order")
    withheld = 0
    if moving_dropout:
        original_count = len(fixes)
        fixes, start, end = withhold_moving_fixes(fixes, legs[0])
        withheld = original_count - len(fixes)
    log = ULog(str(run / "flight.ulg"), ["sensor_combined", "vehicle_attitude"])
    truth = read_trajectory(run / "poses.jsonl")
    truth_times = [t for t, _ in truth]
    samples, gyro_bias, attitude_at = inertial_inputs(log)
    output.parent.mkdir(parents=True, exist_ok=True)
    methods = ("hold_last_fix", "lidar_constant_velocity", "imu_propagation")
    errors = {name: [] for name in methods}
    gaps = {}
    trace = output.with_suffix(".csv")
    with trace.open("w", encoding="utf-8", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(("last_fix_ns", "next_fix_ns", "sample_ns", "reference_east_m", "reference_north_m",
                         *(f"{name}_{field}" for name in methods for field in ("east_m", "north_m", "error_m"))))
        for before, after, stamp, estimates in predictions(fixes, samples, gyro_bias, attitude_at, start, end):
            i = bisect_right(truth_times, stamp) - 1
            if i < 0 or stamp - truth_times[i] > MAX_SKEW_NS:
                raise ValueError("ground truth is missing during a scored prediction")
            reference = truth[i][1][:2]
            distances = [math.dist(estimate, reference) for estimate in estimates]
            gap = gaps.setdefault((before, after), {name: [] for name in methods})
            for name, distance in zip(methods, distances, strict=True):
                gap[name].append(distance)
                errors[name].append(distance)
            writer.writerow((before, after, stamp, *reference,
                             *(v for estimate, distance in zip(estimates, distances, strict=True) for v in (*estimate, distance))))
    if not gaps:
        raise ValueError("no LiDAR gaps longer than 250 ms to score")
    report = {"gaps_scored": len(gaps), "longest_gap_s": max(b-a for a, b in gaps) / NS_PER_SECOND,
              "prediction_samples": len(next(iter(errors.values()))), "gyro_bias_frd_rad_s": gyro_bias,
              "withheld_fixes": withheld,
              "prediction_trace": trace.name,
              "horizontal_error": {name: error_metrics(values) for name, values in errors.items()},
              "gaps": [{"last_fix_ns": a, "next_fix_ns": b, "duration_s": (b-a) / NS_PER_SECOND,
                        "horizontal_error": {name: error_metrics(values) for name, values in gap.items()}}
                       for (a, b), gap in gaps.items()]}
    output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({key: value for key, value in report.items() if key != "gaps"}, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("fixes", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--moving-dropout", action="store_true", help="withhold fixes during the middle of the first leg")
    args = parser.parse_args()
    compare(args.run, args.fixes, args.output, moving_dropout=args.moving_dropout)
