"""Score unarmed IMU timing captures, excluding a fixed startup warm-up."""
import argparse
import hashlib
import json
import shutil
from pathlib import Path
from tempfile import TemporaryDirectory


def main():
    from pyulog import ULog
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    summaries = []
    for capture in sorted(args.run.glob("factor-*")):
        events = json.loads((capture / "ground-events.json").read_text())
        assert events["completed"] and events["ground_only"] and events["arming_commands_sent"] == 0
        with TemporaryDirectory(prefix="inspection-imu-log-") as scratch:
            local = Path(scratch) / "flight.ulg"
            shutil.copyfile(capture / "flight.ulg", local)
            log = ULog(str(local), ["sensor_combined", "vehicle_status", "vehicle_land_detected"])
        imu = log.get_dataset("sensor_combined").data
        status = log.get_dataset("vehicle_status").data
        landed = log.get_dataset("vehicle_land_detected").data
        assert not any(status["arming_state"] == 2), "vehicle armed during ground trial"
        start = (events["first_sim_ms"] + 20_000) * 1000
        end = events["last_sim_ms"] * 1000
        indices = [i for i,t in enumerate(imu["timestamp"]) if start <= int(t) <= end]
        assert indices and int(imu["timestamp"][-1]) >= end - 100_000
        assert all(landed["landed"][i] for i,t in enumerate(landed["timestamp"]) if start <= int(t) <= end)
        upper = 2 * int(log.initial_parameters["EKF2_PREDICT_US"])
        anomalies = [dict(timestamp_us=int(imu["timestamp"][i]),
                          accel_dt_us=int(imu["accelerometer_integral_dt"][i]),
                          gyro_dt_us=int(imu["gyro_integral_dt"][i])) for i in indices
                     if max(int(imu["accelerometer_integral_dt"][i]), int(imu["gyro_integral_dt"][i])) > upper]
        stats = []
        for line in (capture / "stats.log").read_text().splitlines():
            try:
                row = json.loads(line)
                sim = int(row["simTime"].get("sec", 0)) + int(row["simTime"].get("nsec", 0)) / 1e9
                real = int(row["realTime"].get("sec", 0)) + int(row["realTime"].get("nsec", 0)) / 1e9
                step = int(row["stepSize"].get("sec", 0)) + int(row["stepSize"].get("nsec", 0)) / 1e9
                if start / 1e6 <= sim <= end / 1e6:
                    stats.append((sim, real, step))
            except (ValueError, KeyError, TypeError):
                continue
        assert len(stats) >= 2 and {r[2] for r in stats} == {.004}
        result = dict(capture=str(capture), ground_only=True, all_recorded_states_unarmed=True,
                      landed_throughout_window=True, startup_warmup_s=20,
                      requested_speed_factor=events["requested_speed_factor"],
                      window_start_us=start, window_end_us=end, window_duration_s=(end-start)/1e6,
                      logged_imu_samples=len(indices), imu_upper_bound_us=upper,
                      maximum_logged_timestamp_gap_us=max(int(imu["timestamp"][i])-int(imu["timestamp"][i-1])
                                                          for i in indices if i),
                      maximum_raw_accel_dt_us=max(int(imu["accelerometer_integral_dt"][i]) for i in indices),
                      maximum_raw_gyro_dt_us=max(int(imu["gyro_integral_dt"][i]) for i in indices),
                      oversized_raw_intervals=len(anomalies), anomalies=anomalies,
                      integrated_accel_duration_s=sum(int(imu["accelerometer_integral_dt"][i]) for i in indices)/1e6,
                      measured_sim_per_wall_s=(stats[-1][0]-stats[0][0])/(stats[-1][1]-stats[0][1]),
                      unchanged_physics_step_s=.004,
                      parameters={k:v for k,v in log.initial_parameters.items() if k.startswith(("EKF2_", "IMU_", "SENS_IMU", "SIM_GZ", "SDLOG_MODE"))},
                      flight_ulg_sha256=hashlib.sha256((capture / "flight.ulg").read_bytes()).hexdigest())
        (args.output / f"{capture.name}.json").write_text(json.dumps(result, indent=2) + "\n")
        summary = {k:v for k,v in result.items() if k not in ("parameters", "anomalies")}
        summaries.append(summary)
        print(json.dumps(summary), flush=True)
    (args.output / "summary.json").write_text(json.dumps(summaries, indent=2) + "\n")


if __name__ == "__main__":
    main()
