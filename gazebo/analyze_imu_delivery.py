"""Join unarmed Gazebo measurements to raw PX4 IMU records by exact float values.

Receipt times alone cannot identify a measurement. Unique float32 triples after
the installed bridge's FLU-to-FRD transform provide the join instead.
"""
import argparse
import csv
import hashlib
import json
import shutil
import struct
from collections import defaultdict
from pathlib import Path
from tempfile import TemporaryDirectory


def stamp_us(value):
    return int(value.get("sec", 0)) * 1_000_000 + int(value.get("nsec", 0)) // 1000


def json_lines(path):
    for line in path.read_text().splitlines():
        if line.strip():
            yield json.loads(line)


def float_key(x, y, z):
    return struct.pack("fff", float(x), float(y), float(z))


def distribution(values):
    ordered = sorted(values)
    assert ordered
    return dict(count=len(ordered), minimum=ordered[0], median=ordered[len(ordered)//2],
                p99=ordered[min(len(ordered)-1, int(.99*len(ordered)))], maximum=ordered[-1])


def write_csv(path, rows):
    assert rows
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def analyze(capture, output):
    from pyulog import ULog
    output.mkdir()
    events = json.loads((capture/"capture-events.json").read_text())
    assert events["completed"] and events["ground_only"] and events["arming_commands_sent"] == 0
    assert events["exit_codes"] == [0, 0, 0, 0]
    start = (events["first_sim_ms"]+20_000)*1000
    end = events["last_sim_ms"]*1000
    with TemporaryDirectory(prefix="inspection-delivery-analysis-") as scratch:
        local = Path(scratch)/"flight.ulg"
        shutil.copyfile(capture/"flight.ulg", local)
        log = ULog(str(local))
    status = log.get_dataset("vehicle_status").data
    landed = log.get_dataset("vehicle_land_detected").data
    assert not any(status["arming_state"] == 2)
    land_window = [bool(v) for t,v in zip(landed["timestamp"], landed["landed"]) if start <= int(t) <= end]
    assert land_window and all(land_window)
    messages = []
    lookup = {"sensor_accel": defaultdict(list), "sensor_gyro": defaultdict(list)}
    for message in json_lines(capture/"gazebo-imu.log"):
        header = message["header"]
        seq = [int(d["value"][0]) for d in header["data"] if d["key"] == "seq"]
        assert len(seq) == 1
        stamp = stamp_us(header["stamp"])
        messages.append((stamp, seq[0]))
        for name, field in (("sensor_accel", "linearAcceleration"), ("sensor_gyro", "angularVelocity")):
            vector = message[field]
            lookup[name][float_key(vector.get("x", 0), -vector.get("y", 0), -vector.get("z", 0))].append((stamp, seq[0]))
    assert messages and all(a[0] < b[0] for a,b in zip(messages, messages[1:]))
    window = [r for r in messages if start <= r[0] <= end]
    assert window[0][0] <= start+4000 and window[-1][0] >= end-4000
    source_dt = [b[0]-a[0] for a,b in zip(window, window[1:])]
    source_sequence_gaps = [dict(after_stamp_us=b[0], previous_seq=a[1], seq=b[1])
                            for a,b in zip(window, window[1:]) if b[1] != a[1]+1]
    raw_summaries = {}
    for name in lookup:
        data = log.get_dataset(name).data
        rows = []
        unmatched = ambiguous = 0
        for i,t in enumerate(data["timestamp_sample"]):
            t = int(t)
            if not start <= t <= end:
                continue
            matches = lookup[name].get(float_key(data["x"][i], data["y"][i], data["z"][i]), [])
            unmatched += len(matches) == 0
            ambiguous += len(matches) > 1
            if len(matches) != 1:
                continue
            measured, seq = matches[0]
            rows.append(dict(px4_sample_us=t, px4_publish_us=int(data["timestamp"][i]),
                             gazebo_measurement_us=measured, gazebo_seq=seq,
                             receipt_minus_measurement_us=t-measured))
        assert rows and unmatched == 0 and ambiguous == 0, (name, unmatched, ambiguous)
        for i,row in enumerate(rows):
            prev = rows[i-1] if i else row
            row.update(px4_interval_us=row["px4_sample_us"]-prev["px4_sample_us"],
                       measurement_interval_us=row["gazebo_measurement_us"]-prev["gazebo_measurement_us"],
                       sequence_increment=row["gazebo_seq"]-prev["gazebo_seq"])
        write_csv(output/f"{name}-matched.csv", rows)
        anomalous = [r for r in rows[1:] if r["px4_interval_us"] != 4000 or
                     r["measurement_interval_us"] != 4000 or r["sequence_increment"] != 1 or
                     abs(r["receipt_minus_measurement_us"]) > 4000]
        (output/f"{name}-anomalies.json").write_text(json.dumps(anomalous, indent=2)+"\n")
        raw_summaries[name] = dict(unique_exact_matches=len(rows), unmatched=unmatched, ambiguous=ambiguous,
            all_publication_and_sample_timestamps_equal=all(r["px4_sample_us"] == r["px4_publish_us"] for r in rows),
            timestamp_minus_measurement_us=distribution([r["receipt_minus_measurement_us"] for r in rows]),
            receipt_intervals_us=distribution([r["px4_interval_us"] for r in rows[1:]]),
            measurement_intervals_us=distribution([r["measurement_interval_us"] for r in rows[1:]]),
            nonpositive_receipt_intervals=sum(r["px4_interval_us"] <= 0 for r in rows[1:]),
            skipped_measurements_in_logged_stream=sum(max(0,r["sequence_increment"]-1) for r in rows[1:]),
            anomalies=len(anomalous))
    upper = 2*int(log.initial_parameters["EKF2_PREDICT_US"])
    packet_summaries = {}
    for name, time_field, accel_field, gyro_field in (
            ("sensor_combined", "timestamp", "accelerometer_integral_dt", "gyro_integral_dt"),
            ("vehicle_imu", "timestamp_sample", "delta_velocity_dt", "delta_angle_dt")):
        data = log.get_dataset(name).data
        rows = [dict(timestamp_us=int(t), publish_us=int(data["timestamp"][i]),
                     accel_dt_us=int(data[accel_field][i]), gyro_dt_us=int(data[gyro_field][i]))
                for i,t in enumerate(data[time_field]) if start <= int(t) <= end]
        assert rows and rows[-1]["timestamp_us"] >= end-100_000
        anomalies = [r for r in rows if max(r["accel_dt_us"], r["gyro_dt_us"]) > upper]
        write_csv(output/f"{name}.csv", rows)
        (output/f"{name}-oversized.json").write_text(json.dumps(anomalies, indent=2)+"\n")
        packet_summaries[name] = dict(samples=len(rows), oversized_intervals=len(anomalies),
            maximum_accel_dt_us=max(r["accel_dt_us"] for r in rows),
            maximum_gyro_dt_us=max(r["gyro_dt_us"] for r in rows),
            integrated_accel_duration_s=sum(r["accel_dt_us"] for r in rows)/1e6,
            anomalies=anomalies)
    clocks = [(stamp_us(r["sim"]), stamp_us(r["real"])) for r in json_lines(capture/"gazebo-clock.log")]
    clocks = [r for r in clocks if start <= r[0] <= end]
    assert len(clocks)>1
    capture_hashes = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in capture.iterdir() if p.is_file()}
    result = dict(capture=str(capture), all_recorded_states_unarmed=True, landed_throughout_window=True,
        startup_warmup_s=20, window_start_us=start, window_end_us=end, window_duration_s=(end-start)/1e6,
        requested_stall_wall_ms=events["requested_stall_wall_ms"], stall_marker=events.get("stall_marker"),
        measured_sim_per_wall_s=(clocks[-1][0]-clocks[0][0])/(clocks[-1][1]-clocks[0][1]),
        gazebo_imu=dict(messages_in_window=len(window), measurement_intervals_us=distribution(source_dt),
                        sequence_gaps=source_sequence_gaps), raw=raw_summaries, integrated=packet_summaries,
        ulog_dropouts=[dict(timestamp_us=int(d.timestamp), duration_ms=int(d.duration)) for d in log.dropouts],
        imu_upper_bound_us=upper, capture_sha256=capture_hashes,
        limitations="Unarmed controlled process pause with diagnostic logging; not flight validation. Missing raw ULog rows alone do not distinguish logger loss from subscriber loss. Unique value matches identify measurement timestamps, not callback wall time. Native generation-gap counters, when captured, are separate supporting evidence.")
    (output/"summary.json").write_text(json.dumps(result, indent=2)+"\n")
    print(json.dumps({k:v for k,v in result.items() if k not in ("capture_sha256", "limitations")}), flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    results = [analyze(p, args.output/p.name) for p in sorted(args.run.glob("stall-*"))]
    assert len(results) >= 2
    (args.output/"summary.json").write_text(json.dumps(results, indent=2)+"\n")


if __name__ == "__main__":
    main()
