"""Read native controller-output telemetry without changing flight qualification."""
import argparse
from bisect import bisect_right
import csv
import hashlib
import json
import math
from pathlib import Path
import shutil
import sys
from tempfile import TemporaryDirectory

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from drone_inspection.clearance import read_trajectory
from drone_inspection.gps_denied_hover import interpolate_position
from drone_inspection.sitl_route import ned_delta
from gazebo.audit_landing_response import dwell


def sha(path): return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    from pyulog import ULog
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run",type=Path)
    parser.add_argument("--analysis",type=Path,required=True)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    shutil.copyfile(Path(__file__),args.output/Path(__file__).name)
    scorepath=args.analysis/"qualification.json"
    score=json.loads(scorepath.read_text())
    paths=[scorepath,args.run/"flight.ulg",args.run/"poses.jsonl"]
    hashes={str(p):sha(p) for p in paths}
    with TemporaryDirectory(prefix="inspection-controller-diagnostics-") as temp:
        local=Path(temp)/"flight.ulg"
        shutil.copyfile(args.run/"flight.ulg",local)
        log=ULog(str(local),["vehicle_local_position_setpoint","vehicle_attitude_setpoint",
            "vehicle_local_position","vehicle_attitude","vehicle_land_detected"])
    control=log.get_dataset("vehicle_local_position_setpoint").data
    desired_attitude=log.get_dataset("vehicle_attitude_setpoint").data
    local=log.get_dataset("vehicle_local_position").data
    attitude=log.get_dataset("vehicle_attitude").data
    landed=log.get_dataset("vehicle_land_detected").data
    command=score["lifecycle"]["mode_timing"]["native_land_command_us"]
    auto=score["lifecycle"]["mode_timing"]["native_auto_land_us"]
    contacts=[int(t) for t,v in zip(landed["timestamp"],landed["ground_contact"],strict=True) if t>=command and v]
    finish=min(command+3_000_000,contacts[0] if contacts else command+3_000_000)
    truth=read_trajectory(args.run/"poses.jsonl",complete_lines_only=True)
    rows=[]
    for i,t in enumerate(control["timestamp"]):
        t=int(t)
        if not command<=t<finish: continue
        j=bisect_right(local["timestamp"],t)-1
        a=bisect_right(attitude["timestamp"],t)-1
        b=bisect_right(desired_attitude["timestamp"],t)-1
        assert min(j,a,b)>=0
        age=max(t-int(local["timestamp"][j]),t-int(attitude["timestamp"][a]),t-int(desired_attitude["timestamp"][b]))
        assert age<=20000
        # Centre difference over 40 ms, at the estimator sample time; offline only.
        stamp=int(local["timestamp_sample"][j])*1000
        before=interpolate_position(truth,stamp-20_000_000)
        after=interpolate_position(truth,stamp+20_000_000)
        assert before is not None and after is not None
        velocity=ned_delta(tuple((y-x)/.04 for x,y in zip(before,after,strict=True)))
        qa=[float(attitude[f"q[{axis}]"][a]) for axis in range(4)]
        qb=[float(desired_attitude[f"q_d[{axis}]"][b]) for axis in range(4)]
        cosine=min(1.,abs(sum(x*y for x,y in zip(qa,qb,strict=True)))/math.sqrt(sum(v*v for v in qa)*sum(v*v for v in qb)))
        row=dict(relative_sim_s=(t-command)/1e6,maximum_alignment_age_us=age,
            attitude_error_deg=math.degrees(2*math.acos(cosine)))
        for axis,name in enumerate("xyz"):
            row.update({f"requested_v{name}":float(control["v"+name][i]),
                f"requested_a{name}":float(control[f"acceleration[{axis}]"][i]),
                f"requested_thrust_{name}":float(control[f"thrust[{axis}]"][i]),
                f"estimated_v{name}":float(local["v"+name][j]),
                f"truth_v{name}":velocity[axis]})
        assert all(math.isfinite(v) for v in row.values())
        row["xy_velocity_estimate_error_m_s"]=math.hypot(row["truth_vx"]-row["estimated_vx"],row["truth_vy"]-row["estimated_vy"])
        rows.append(row)
    assert rows
    with (args.output/"controller-response.csv").open("w",newline="") as stream:
        writer=csv.DictWriter(stream,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    def signal(prefix):
        return [(command+round(r["relative_sim_s"]*1e6),math.hypot(r[prefix+"vx"],r[prefix+"vy"]))
            for r in rows if command+r["relative_sim_s"]*1e6>=auto]
    signal_windows={}
    for prefix in ("requested_","estimated_","truth_"):
        signal_windows[prefix.rstrip("_")]=dwell(signal(prefix),command)
    stages={}
    for first,last in ((0.,.5),(.5,1.),(1.,1.5),(1.5,2.),(2.,2.5)):
        selected=[r for r in rows if first<=r["relative_sim_s"]<last]
        if not selected: continue
        stages[f"{first:g}-{last:g}s"]=dict(samples=len(selected),
            max_xy_velocity_estimate_error_m_s=max(r["xy_velocity_estimate_error_m_s"] for r in selected),
            mean_attitude_error_deg=sum(r["attitude_error_deg"] for r in selected)/len(selected),
            mean_requested_north_acceleration_m_s2=sum(r["requested_ax"] for r in selected)/len(selected),
            mean_truth_north_speed_m_s=sum(r["truth_vx"] for r in selected)/len(selected),
            mean_estimated_north_speed_m_s=sum(r["estimated_vx"] for r in selected)/len(selected))
    assert all(sha(Path(p))==h for p,h in hashes.items())
    report=dict(observation_only=True,original_qualification_passed=score["qualification_passed"],
        original_failed_checks=score["failed_checks"],actual_qualification_stop_sim_s=score["stopping"]["command_to_stop_confirmation_sim_s"] if score["stopping"] else None,
        diagnostic_signal_dwell_before_ground_contact_sim_s=signal_windows,
        first_ground_contact_sim_s=(contacts[0]-command)/1e6 if contacts else None,
        controller_samples=len(rows),max_controller_gap_sim_s=max((b["relative_sim_s"]-a["relative_sim_s"] for a,b in zip(rows,rows[1:])),default=None),
        max_alignment_age_us=max(r["maximum_alignment_age_us"] for r in rows),stages=stages,
        source_hashes=hashes,qualification_changed=False,
        limitations="Observed controller outputs include PID corrections; velocity-integrator state is not separately logged. Truth diagnostic velocity uses a 40ms centre difference, distinct from the original actual-stop metric. Attitude error is the full quaternion angle. No hardware or invalid-navigation recovery qualification.")
    (args.output/"controller-audit.json").write_text(json.dumps(report,indent=2)+"\n")
    print(json.dumps(report,indent=2))


if __name__=="__main__": main()
