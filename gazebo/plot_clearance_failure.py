"""Plot the rejected segment's actual clearance and saved timing evidence."""
import argparse
import json
import math
import sys
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from drone_inspection.vertical_trial import clearance_bound
from drone_inspection.multilevel import read_room


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("window",type=Path)
    parser.add_argument("timing",type=Path)
    args=parser.parse_args()
    window=json.loads((args.window/"tracking-window.json").read_text())
    timing=json.loads(args.timing.read_text())
    event=next(e for e in timing["anomalies"] if window["segment_events"]["leg_start_ns"] <= e["timestamp_us"]*1000 <= window["segment_events"]["leg_settled_ns"])
    origin=window["origin_world_enu_m"]
    room,obstacles=read_room(Path("gazebo/worlds/partitioned_inspection.sdf"))
    rows=[r for r in window["timeline"] if r["since_start_s"]>=-1]
    points=[(origin[0]+r["truth_ned_m"][1],origin[1]+r["truth_ned_m"][0],origin[2]-r["truth_ned_m"][2]) for r in rows]
    clearances=[clearance_bound((p,p),room,obstacles) for p in points]
    minimum=min(range(len(rows)),key=lambda i:clearances[i])
    assert abs(clearances[minimum]-.13524234185332862)<1e-9
    start=window["segment_events"]["leg_start_ns"]
    result=dict(scoring_only=True,failed_handoff=21,failed_segment=3,
                minimum_clearance_m=clearances[minimum],required_clearance_m=.15,
                shortfall_m=.15-clearances[minimum],minimum_world_center_height_m=points[minimum][2],
                minimum_timestamp_ns=rows[minimum]["timestamp_ns"],
                oversized_imu_timestamp_us=event["timestamp_us"],raw_interval_us=event["accel_dt_us"],
                recorded_ekf_vertical_velocity_step_m_s=event["ekf_down_velocity_jump_m_s"],
                delayed_state_publication_ms=(event["ekf_publication_us"]-event["timestamp_us"])/1000,
                minimum_clearance_delay_after_packet_s=(rows[minimum]["timestamp_ns"]-event["timestamp_us"]*1000)/1e9,
                no_estimator_reset_in_window=not window["reset_changes"],
                interpretation="Oversized IMU packet precedes the estimated-climb/thrust-reduction/physical-descent sequence. Consistent with the previously source-audited timing-clamp mechanism; not a complete estimator replay or isolated causal experiment.")
    output=args.window/"clearance-failure.json"
    assert not output.exists()
    output.write_text(json.dumps(result,indent=2)+"\n")
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    times=[r["since_start_s"] for r in rows]
    fig,axes=plt.subplots(2,1,figsize=(10,6.5),sharex=True,layout="constrained")
    axes[0].plot(times,[p[2] for p in points],color="#151515",label="Recorded world center height")
    axes[0].plot(times,[origin[2]-r["vehicle_local_position"]["z"] for r in rows],color="#ce7c00",label="PX4 height estimate, same frame")
    axes[0].plot(times,[origin[2]-r["trajectory_setpoint"]["position[2]"] for r in rows],color="#5361ac",linestyle="--",label="Commanded height, same frame")
    axes[0].set_ylabel("Height above modeled floor (m)")
    axes[0].legend(fontsize=8,loc="lower right")
    axes[1].plot(times,clearances,color="#151515",label="Extra clearance beyond 0.50 m airframe sphere")
    axes[1].axhline(.15,color="#b12b3a",linestyle="--",label="Required minimum: 0.150 m")
    axes[1].scatter([times[minimum]],[clearances[minimum]],color="#b12b3a",zorder=3)
    axes[1].set_ylabel("Sampled extra clearance (m)")
    axes[1].set_xlabel("Seconds from segment departure")
    axes[1].legend(fontsize=8,loc="lower left")
    packet=(event["timestamp_us"]*1000-start)/1e9
    for axis in axes:
        axis.axvline(packet,color="#777",linestyle=":",linewidth=1,label="Oversized IMU packet")
        axis.grid(alpha=.2)
    fig.suptitle("Rejected flight: handoff 21, segment 3 clearance excursion")
    for suffix in ("png","svg"):
        path=args.window/f"clearance-failure.{suffix}"
        assert not path.exists()
        fig.savefig(path,dpi=160)
    plt.close(fig)
    print(json.dumps(result,indent=2))


if __name__=="__main__":
    main()
