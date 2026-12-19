"""Compare raw subscriber timing and actual estimator packet duration after pauses."""
import argparse
import csv
import json
from pathlib import Path


def main():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("captures",type=Path)
    parser.add_argument("analysis",type=Path)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    fig,axes=plt.subplots(2,3,figsize=(12,6),sharex=True,sharey=True,constrained_layout=True)
    for column,(label,title) in enumerate((("trace8","Original 8-entry raw queues"),
            ("queue64","64-entry queues only"),("ordered64","64-entry queues + ordered scheduling"))):
        events=json.loads((args.captures/label/"stall-120ms/capture-events.json").read_text())
        origin=events["stall_marker"]["last_attitude_sim_ms"]*1000
        for row,(kind,field) in enumerate((("A","sample_interval_us"),("E","accel_dt_us"))):
            data=list(csv.DictReader((args.analysis/label/f"trace-{kind}.csv").open()))
            samples=[((int(r["sample_us"])-origin)/1e6,int(r[field])/1000) for r in data]
            samples=[p for p in samples if -.15<=p[0]<=1.4]
            ax=axes[row,column]
            ax.plot([p[0] for p in samples],[p[1] for p in samples],".-",ms=3,lw=1,color="#176b92")
            ax.axvline(0,ls=":",color="#777777",lw=1)
            ax.set_xlim(-.15,1.4)
            ax.set_ylim(0,65)
            ax.grid(alpha=.2)
            if row==0:
                ax.set_title(title,fontsize=10)
            else:
                ax.axhline(20,ls="--",color="#ba3d30",lw=1)
                ax.set_xlabel("Simulation time after pause marker (s)")
    axes[0,0].set_ylabel("Raw sample interval\nat IMU subscriber (ms)")
    axes[1,0].set_ylabel("IMU packet duration\nat EKF input (ms)")
    fig.suptitle("Unarmed pause comparison: source IMU remains at 4 ms in every trial",fontsize=13)
    fig.supxlabel("Dashed red line: unchanged 20 ms estimator integration-time upper bound",fontsize=10)
    for suffix in ("png","svg"):
        fig.savefig(args.output/f"queue-comparison.{suffix}",dpi=160)


if __name__=="__main__":
    main()
