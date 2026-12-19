"""Plot the separately recorded Gazebo, logged raw and integrated IMU streams."""
import argparse
import csv
import json
from pathlib import Path


def main():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("analysis", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    events = json.loads((args.capture/"capture-events.json").read_text())
    origin = events["stall_marker"]["last_attitude_sim_ms"]*1000
    source = []
    for line in (args.capture/"gazebo-imu.log").read_text().splitlines():
        if line.strip():
            stamp = json.loads(line)["header"]["stamp"]
            source.append(int(stamp.get("sec",0))*1_000_000+int(stamp.get("nsec",0))//1000)
    raw = list(csv.DictReader((args.analysis/"sensor_accel-matched.csv").open()))
    integrated = list(csv.DictReader((args.analysis/"vehicle_imu.csv").open()))
    streams = [([(t-origin)/1000 for t in source[1:]],
                [(b-a)/1000 for a,b in zip(source,source[1:])], "Gazebo measurement intervals"),
               ([(int(r["px4_sample_us"])-origin)/1000 for r in raw],
                [int(r["px4_interval_us"])/1000 for r in raw], "Intervals between logged raw samples"),
               ([(int(r["timestamp_us"])-origin)/1000 for r in integrated],
                [int(r["accel_dt_us"])/1000 for r in integrated], "PX4 integrated packet duration")]
    fig, axes = plt.subplots(3,1,figsize=(10,7.2),sharex=True,constrained_layout=True)
    for ax,(times,values,label) in zip(axes,streams):
        selected = [(t,v) for t,v in zip(times,values) if -60<=t<=160]
        ax.plot([r[0] for r in selected],[r[1] for r in selected],"o-",lw=1.2,ms=3)
        ax.axvline(0,color="#777777",ls=":",lw=1)
        ax.set_ylim(0,40)
        ax.set_ylabel("Interval (ms)")
        ax.set_title(label,loc="left",fontsize=11)
        ax.grid(alpha=.2)
    axes[-1].axhline(20,color="#b33b2e",ls="--",lw=1,label="Unchanged EKF upper time bound: 20 ms")
    axes[-1].legend(loc="upper right",fontsize=9)
    axes[-1].set_xlabel("Simulation time relative to last attitude message before pause (ms)")
    fig.suptitle("Unarmed controlled pause: regular source, oversized integrated packet",fontsize=13)
    for suffix in ("png","svg"):
        fig.savefig(args.output/f"controlled-pause.{suffix}",dpi=160)


if __name__ == "__main__":
    main()
