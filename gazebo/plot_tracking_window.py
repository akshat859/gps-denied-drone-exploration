"""Plot the saved tracking audit using recorded estimates and scoring truth."""
import argparse
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from drone_inspection.planned_leg import point_segment_distance


def main():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("audit", type=Path)
    args = parser.parse_args()
    audit = json.loads(args.audit.read_text())
    output = args.audit.parent / "tracking-window"
    for suffix in (".png", ".svg"):
        if output.with_suffix(suffix).exists():
            raise FileExistsError(output.with_suffix(suffix))
    rows = [r for r in audit["timeline"] if r["since_start_s"] >= -1]
    times = [r["since_start_s"] for r in rows]
    fig, axes = plt.subplots(2, 1, figsize=(10, 6.5), sharex=True, layout="constrained")
    axes[0].plot(times, [-r["truth_ned_m"][2] for r in rows], color="#151515", label="Recorded simulator truth (scoring only)")
    axes[0].plot(times, [-r["vehicle_local_position"]["z"] for r in rows], color="#d57800", label="PX4 height estimate")
    axes[0].plot(times, [-r["vehicle_visual_odometry"]["position[2]"] for r in rows], color="#13827b", label="Received LiDAR height")
    axes[0].plot(times, [-r["trajectory_setpoint"]["position[2]"] for r in rows], color="#5361ac", linestyle="--", label="Commanded height")
    axes[0].set_ylabel("Height relative to launch origin (m)")
    axes[0].legend(loc="lower right", fontsize=8)
    segment = audit["segment_events"]
    path_error = [point_segment_distance(r["truth_ned_m"], segment["leg_start_ned_m"], segment["leg_end_ned_m"]) for r in rows]
    estimator_error = [math.dist(tuple(r["vehicle_local_position"][a] for a in "xyz"),
                                 r["vehicle_local_position"]["truth_ned_at_sample_m"]) for r in rows]
    axes[1].plot(times, path_error, color="#151515", label="Distance from commanded segment")
    axes[1].plot(times, estimator_error, color="#d57800", label="PX4 position error at sample time")
    axes[1].axhline(.15, color="#b12b3a", linestyle="--", label="Unchanged 0.150 m limit")
    axes[1].set_ylabel("3D error (m)")
    axes[1].set_xlabel("Seconds from recorded segment departure")
    axes[1].legend(loc="upper right", fontsize=8)
    for axis in axes:
        axis.axvline(0, color="#777777", linewidth=.8)
        axis.axvline(audit["peak_since_start_s"], color="#777777", linewidth=.8, linestyle=":")
        axis.grid(alpha=.2)
        axis.set_xlim(-1, times[-1])
    fig.suptitle(f"Recorded handoff {audit['handoff']}, segment {audit['segment']}: altitude transient")
    for suffix in (".png", ".svg"):
        fig.savefig(output.with_suffix(suffix), dpi=160)
    plt.close(fig)
    print(output.with_suffix(".png"))


if __name__ == "__main__":
    main()
