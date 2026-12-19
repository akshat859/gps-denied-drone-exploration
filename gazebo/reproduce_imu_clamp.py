"""Compare a recorded IMU/velocity step with PX4's timing-clamp gravity term."""
import argparse
import csv
import hashlib
import json
import subprocess
import zipfile
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("window", type=Path)
    parser.add_argument("timing_audit", type=Path)
    parser.add_argument("--px4", type=Path, default=Path.home() / "PX4-Autopilot")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    audit = json.loads(args.timing_audit.read_text())
    event = max((r for r in audit["anomalies"] if r["airborne"]), key=lambda r:r["accel_dt_us"])
    before, after = event["ekf_before_sample_us"], event["ekf_after_sample_us"]
    raw = list(csv.DictReader((args.window / "sensor_combined.csv").open()))
    packets = [r for r in raw if before < int(r["timestamp"]) <= after]
    integrated_us = sum(int(r["accelerometer_integral_dt"]) for r in packets)
    assert integrated_us == after - before
    upper_us = audit["ekf_dt_bounds_us"][1]
    clipped_us = min(integrated_us, upper_us)
    body_z_delta = sum(float(r["accelerometer_m_s2[2]"]) * int(r["accelerometer_integral_dt"]) / 1e6 for r in packets)
    gravity_delta = -9.80665 * (integrated_us - clipped_us) / 1e6
    actual = event["ekf_down_velocity_jump_m_s"]
    assert abs(gravity_delta - actual) < .002
    files = ("src/modules/ekf2/EKF/estimator_interface.cpp", "src/modules/ekf2/EKF/ekf.cpp",
             "src/modules/ekf2/EKF/imu_down_sampler/imu_down_sampler.cpp", "src/modules/ekf2/EKF2.cpp",
             "src/modules/sensors/vehicle_imu/VehicleIMU.cpp")
    hashes = {p:hashlib.sha256((args.px4 / p).read_bytes()).hexdigest() for p in files}
    with zipfile.ZipFile(args.output / "px4-timing-source.zip", "x", zipfile.ZIP_DEFLATED) as archive:
        for path in files:
            archive.write(args.px4 / path, path)
    result = dict(scoring_only=True, analytic_model="level-hover gravity balance; not a full EKF replay or a controller fix",
                  px4_commit=subprocess.check_output(["git", "-C", str(args.px4), "rev-parse", "HEAD"], text=True).strip(),
                  source_sha256=hashes, raw_packets=packets, event=event,
                  integrated_dt_us=integrated_us, clamped_dt_us=clipped_us,
                  gravity_compensation_shortfall_m_s=gravity_delta,
                  recorded_velocity_step_m_s=actual, absolute_step_residual_m_s=abs(gravity_delta-actual),
                  measured_body_z_delta_m_s=body_z_delta,
                  level_prediction_with_clamped_dt_m_s=body_z_delta+9.80665*clipped_us/1e6,
                  level_prediction_with_full_dt_m_s=body_z_delta+9.80665*integrated_us/1e6)
    (args.output / "reproduction.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({k:v for k,v in result.items() if k not in ("source_sha256", "raw_packets")}, indent=2))

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    states = list(csv.DictReader((args.window / "estimator_states.csv").open()))
    origin = event["timestamp_us"]
    selected = [r for r in raw if -0.3 <= (int(r["timestamp"])-origin)/1e6 <= 1.6]
    selected_states = [r for r in states if -0.3 <= (int(r["timestamp"])-origin)/1e6 <= 1.6]
    fig, axes = plt.subplots(2, 1, figsize=(9, 6), sharex=True, layout="constrained")
    axes[0].step([(int(r["timestamp"])-origin)/1e6 for r in selected],
                 [int(r["accelerometer_integral_dt"])/1000 for r in selected], where="post", color="#137f78")
    axes[0].axhline(upper_us/1000, color="#b12b3a", linestyle="--", label="EKF maximum integration time")
    axes[0].set_ylabel("IMU integration interval (ms)")
    axes[0].legend(fontsize=8)
    axes[1].plot([(int(r["timestamp"])-origin)/1e6 for r in selected_states],
                 [float(r["states[6]"]) for r in selected_states], color="#bd6800", label="Delayed EKF vertical velocity")
    axes[1].scatter([(event["ekf_publication_us"]-origin)/1e6],
                    [event["ekf_down_velocity_after_m_s"]], color="#161616", zorder=3)
    axes[1].set_ylabel("NED vertical velocity (m/s)")
    axes[1].set_xlabel("Seconds from the oversized IMU packet")
    axes[1].legend(fontsize=8)
    for axis in axes:
        axis.axvline(0, color="#777", linewidth=.8)
        axis.axvline((event["ekf_publication_us"]-origin)/1e6, color="#777", linestyle=":", linewidth=.8)
        axis.grid(alpha=.2)
        axis.set_xlim(-.3, 1.6)
    fig.suptitle("Recorded IMU timing gap and delayed estimator response")
    for suffix in ("png", "svg"):
        fig.savefig(args.output / f"imu-timing-step.{suffix}", dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    main()
