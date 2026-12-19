"""Audit a recorded registered segment without changing its score or flight data."""
import argparse
import csv
import json
import math
import sys
from bisect import bisect_right
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from drone_inspection.clearance import read_trajectory
from drone_inspection.gps_denied_hover import interpolate_position
from drone_inspection.planned_leg import point_segment_distance
from drone_inspection.sitl_route import ned_delta

TOPICS = ("vehicle_local_position", "vehicle_visual_odometry", "vehicle_local_position_setpoint",
          "trajectory_setpoint", "vehicle_attitude_setpoint", "vehicle_thrust_setpoint",
          "actuator_motors", "estimator_status_flags", "vehicle_attitude", "sensor_combined",
          "vehicle_imu", "estimator_sensor_bias", "estimator_aid_src_ev_hgt",
          "estimator_aid_src_baro_hgt", "estimator_aid_src_ev_pos", "estimator_states",
          "estimator_status", "estimator_event_flags")


def scalar(value):
    value = value.item() if hasattr(value, "item") else value
    return None if isinstance(value, float) and not math.isfinite(value) else value


def main():
    from pyulog import ULog

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--handoff", type=int, required=True, help="one-based handoff number")
    parser.add_argument("--segment", type=int, required=True, help="one-based segment number")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    events = json.loads((args.run / "hover_events.json").read_text())
    segment = events["registered_sortie"]["handoffs"][args.handoff - 1]["segments"][args.segment - 1]
    start, end = segment["leg_start_ns"], segment["leg_settled_ns"]
    truth = read_trajectory(args.run / "poses.jsonl", complete_lines_only=True)
    origin = interpolate_position(truth, events["lidar_origin_ns"])

    def reference(stamp):
        point = interpolate_position(truth, stamp)
        return ned_delta(tuple(p - o for p, o in zip(point, origin))) if point else None

    points = [(start, reference(start)),
              *((t, reference(t)) for t, _ in truth if start < t < end), (end, reference(end))]
    peak_stamp, peak_position = max(points, key=lambda p: point_segment_distance(
        p[1], segment["leg_start_ned_m"], segment["leg_end_ned_m"]))
    maximum_error = point_segment_distance(peak_position, segment["leg_start_ned_m"], segment["leg_end_ned_m"])
    log = ULog(str(args.run / "flight.ulg"), list(TOPICS))
    datasets = {data.name: data.data for data in log.data_list if data.multi_id == 0}
    window_start, window_end = start - 5_000_000_000, end + 5_000_000_000

    def snapshot(data, stamp):
        i = bisect_right(data["timestamp"], stamp // 1000) - 1
        if i < 0:
            return None
        row = {key: scalar(values[i]) for key, values in data.items()}
        row["receipt_age_s"] = (stamp - int(data["timestamp"][i]) * 1000) / 1e9
        if "timestamp_sample" in data:
            row["truth_ned_at_sample_m"] = reference(int(data["timestamp_sample"][i]) * 1000)
        return row

    inventory, extrema, resets = {}, {}, []
    for topic, data in datasets.items():
        samples = [i for i, t in enumerate(data["timestamp"])
                   if window_start <= int(t) * 1000 <= window_end]
        inventory[topic] = dict(fields=list(data), window_samples=len(samples))
        with (args.output / f"{topic}.csv").open("w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(("since_start_s", *data))
            for i in samples:
                writer.writerow(((int(data["timestamp"][i]) * 1000 - start) / 1e9,
                                 *(scalar(data[key][i]) for key in data)))
        for key, values in data.items():
            if "reset_counter" in key:
                for i in samples:
                    if i and values[i] != values[i - 1]:
                        resets.append(dict(topic=topic, field=key, since_start_s=(int(data["timestamp"][i]) * 1000 - start) / 1e9,
                                           before=scalar(values[i - 1]), after=scalar(values[i])))
        if topic == "vehicle_local_position":
            for key in ("x", "y", "z", "vx", "vy", "vz", "ax", "ay", "az", "z_deriv"):
                if key in data and samples:
                    extrema[key] = dict(minimum=min(float(data[key][i]) for i in samples),
                                        maximum=max(float(data[key][i]) for i in samples))

    stamps = sorted(set([start - 2_000_000_000, start - 1_000_000_000, start, peak_stamp, end,
                         *range(start - 1_000_000_000, end, 100_000_000)]))
    timeline = [dict(timestamp_ns=t, since_start_s=(t - start) / 1e9, truth_ned_m=reference(t),
                     **{topic: snapshot(data, t) for topic, data in datasets.items()}) for t in stamps]
    result = dict(run=str(args.run), handoff=args.handoff, segment=args.segment,
                  scoring_only=True, segment_events=segment, origin_world_enu_m=origin,
                  peak_timestamp_ns=peak_stamp, peak_since_start_s=(peak_stamp - start) / 1e9,
                  maximum_distance_to_leg_m=maximum_error,
                  peak_truth_ned_m=peak_position, local_window_extrema=extrema,
                  reset_changes=resets, topics=inventory,
                  missing_topics=sorted(set(TOPICS) - datasets.keys()), timeline=timeline)
    (args.output / "tracking-window.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print(json.dumps({key: value for key, value in result.items() if key != "timeline"}, indent=2))
    print("PEAK", json.dumps(next(row for row in timeline if row["timestamp_ns"] == peak_stamp)))


if __name__ == "__main__":
    main()
