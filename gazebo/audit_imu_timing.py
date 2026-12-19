"""Audit recorded IMU integration intervals against PX4's EKF timing bounds."""
import argparse
import json
import shutil
from bisect import bisect_left, bisect_right
from pathlib import Path
from tempfile import TemporaryDirectory


def main():
    from pyulog import ULog

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", nargs="+", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    summaries = []
    for run in args.runs:
        topics = ("sensor_combined", "vehicle_imu", "estimator_states", "vehicle_local_position",
                  "vehicle_land_detected", "estimator_selector_status", "sensor_selection")
        with TemporaryDirectory(prefix="inspection-imu-audit-") as scratch:
            local = Path(scratch) / "flight.ulg"
            shutil.copyfile(run / "flight.ulg", local)
            log = ULog(str(local), list(topics))
        params = {key: value for key, value in log.initial_parameters.items()
                  if key.startswith(("EKF2_PREDICT", "EKF2_MULTI", "SENS_IMU", "IMU_INTEG"))}
        predict_us = int(log.initial_parameters["EKF2_PREDICT_US"])
        datasets = {(d.name, d.multi_id): d.data for d in log.data_list}
        imu = datasets["sensor_combined", 0]
        states = datasets["estimator_states", 0]
        landed = datasets["vehicle_land_detected", 0]
        minimum, maximum = .5 * predict_us, 2 * predict_us
        anomalies = []
        for i, t in enumerate(imu["timestamp"]):
            dt_a, dt_g = int(imu["accelerometer_integral_dt"][i]), int(imu["gyro_integral_dt"][i])
            # These are raw input intervals; the EKF downsampler can combine several.
            if max(dt_a, dt_g) <= maximum:
                continue
            land_i = bisect_right(landed["timestamp"], int(t)) - 1
            airborne = land_i >= 0 and not bool(landed["landed"][land_i])
            state_i = bisect_left(states["timestamp_sample"], int(t))
            before_i = state_i - 1
            detail = dict(timestamp_us=int(t), accel_dt_us=dt_a, gyro_dt_us=dt_g,
                          receipt_gap_us=int(t) - int(imu["timestamp"][i-1]) if i else None,
                          airborne=airborne, accel_z_m_s2=float(imu["accelerometer_m_s2[2]"][i]))
            if 0 <= before_i < state_i < len(states["timestamp"]):
                detail.update(ekf_before_sample_us=int(states["timestamp_sample"][before_i]),
                              ekf_after_sample_us=int(states["timestamp_sample"][state_i]),
                              ekf_publication_us=int(states["timestamp"][state_i]),
                              ekf_down_velocity_before_m_s=float(states["states[6]"][before_i]),
                              ekf_down_velocity_after_m_s=float(states["states[6]"][state_i]))
                detail["ekf_down_velocity_jump_m_s"] = (detail["ekf_down_velocity_after_m_s"] -
                                                        detail["ekf_down_velocity_before_m_s"])
                # Hover-only diagnostic: gravity compensation omitted by clamping a long
                # accumulated delta while retaining the delta itself. Not a flight model.
                interval = int(t) - detail["ekf_before_sample_us"]
                detail["candidate_accumulated_dt_us"] = interval
                detail["hover_gravity_mismatch_m_s"] = -9.80665 * max(0, interval - maximum) / 1e6
            anomalies.append(detail)
        name = run.name
        result = dict(run=str(run), scoring_only=True, initial_parameters=params,
                      ekf_dt_bounds_us=[minimum, maximum],
                      topics=[dict(name=k[0], instance=k[1], samples=len(v["timestamp"])) for k,v in datasets.items()],
                      maximum_raw_accel_dt_us=max(map(int, imu["accelerometer_integral_dt"])),
                      maximum_raw_gyro_dt_us=max(map(int, imu["gyro_integral_dt"])),
                      oversized_raw_intervals=len(anomalies),
                      airborne_oversized_raw_intervals=sum(r["airborne"] for r in anomalies), anomalies=anomalies)
        (args.output / f"{name}.json").write_text(json.dumps(result, indent=2) + "\n")
        summary = {key:value for key,value in result.items() if key not in ("topics", "anomalies")}
        summaries.append(summary)
        print(json.dumps(summary), flush=True)
    (args.output / "summary.json").write_text(json.dumps(summaries, indent=2) + "\n")


if __name__ == "__main__":
    main()
