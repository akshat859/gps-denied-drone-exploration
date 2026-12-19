"""Export a static diagnostic figure from preserved offline measurements."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import shutil


def main():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    trace=Path("output/gazebo/velocity-timing-audit-2026-12-01-v3/fault-current.csv")
    contract=Path("output/gazebo/odometry-timestamp-contract-analysis-2026-12-01-v3/timestamp-contract.json")
    rows=[{k:float(v) for k,v in row.items()} for row in csv.DictReader(trace.open())]
    report=json.loads(contract.read_text())
    fig,axes=plt.subplots(3,1,figsize=(10,9),gridspec_kw={"height_ratios":[1.5,1.2,1]},layout="constrained")
    t=[r["relative_sim_s"] for r in rows]
    axes[0].plot(t,[r["actual_vx"] for r in rows],color="#242a35",label="Simulator truth (offline)",linewidth=2)
    axes[0].plot(t,[r["estimated_vx"] for r in rows],color="#246bc0",label="PX4 estimated north velocity",linewidth=1.7)
    axes[0].axhspan(-.03,.03,color="#c5dfca",alpha=.4,label="North-component band; XY norm + dwell required")
    axes[0].axvline(1.5,color="#aa3131",linestyle="--",label="Stop-confirmation deadline")
    axes[0].set(ylabel="North velocity (m/s)",title="A. Estimated and actual stopping differ")
    axes[0].legend(loc="upper right",fontsize=8)
    axes[1].plot(t,[r["requested_vs_true_tilt_deg"] for r in rows],color="#a05c00",label="Requested tilt vs true tilt")
    axes[1].plot(t,[r["estimated_tilt_vs_truth_deg"] for r in rows],color="#246bc0",label="Estimated tilt vs true tilt")
    axes[1].set(ylabel="Tilt difference (degrees)",title="B. Separate tilt estimation from physical tilt response",xlabel="Simulation seconds after native landing command")
    axes[1].legend(loc="upper right",fontsize=8)
    for ax in axes[:2]:
        ax.set_xlim(-.1,2.25)
        ax.grid(alpha=.2)
        ax.axvspan(1.8,2.25,color="#dddddd",alpha=.5)
    x=[0,1,2]
    axes[2].bar([v-.18 for v in x],[0,40,80],width=.35,color="#246bc0",label="Supplied age relative to last native attitude time")
    axes[2].bar([v+.18 for v in x],[0,0,0],width=.35,color="#aa3131",label="Native publication minus native sample time")
    axes[2].scatter([v+.18 for v in x],[0,0,0],color="#aa3131",zorder=4)
    axes[2].set(xticks=x,xticklabels=["0 ms group","40 ms group","80 ms group"],ylabel="Age (ms)",ylim=(-4,100),
        title=f"C. Receive-time fallback erased age in all {report['matched']} matched unarmed probes")
    axes[2].legend(loc="upper left",fontsize=8)
    axes[2].grid(axis="y",alpha=.2)
    fig.suptitle("Measurement time must survive the navigation interface",fontsize=15,weight="bold")
    fig.supxlabel("Offline evidence only. Grey region excluded from waveform fitting. Original stop score: 2.020 s (failed).",fontsize=9)
    for extension in ("png","pdf"): fig.savefig(args.output/f"timing-summary.{extension}",dpi=180)
    plt.close(fig)
    shutil.copyfile(Path(__file__),args.output/Path(__file__).name)
    (args.output/"input-hashes.json").write_text(json.dumps({str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in (trace,contract)},indent=2)+"\n")


if __name__=="__main__": main()
