"""Retain the native trajectory/actual-state handoff around the landing command."""
import argparse
import csv
import json
import math
import shutil
import sys
from bisect import bisect_right
from pathlib import Path
from tempfile import TemporaryDirectory

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from drone_inspection.clearance import read_trajectory
from drone_inspection.gps_denied_hover import interpolate_position
from drone_inspection.sitl_route import ned_delta


def main():
    from pyulog import ULog
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run",type=Path)
    parser.add_argument("--analysis",type=Path,required=True)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    score=json.loads((args.analysis/"qualification.json").read_text())
    event=json.loads((args.run/"hover_events.json").read_text())
    command=score["lifecycle"]["mode_timing"]["native_land_command_us"]
    truth=read_trajectory(args.run/"poses.jsonl",complete_lines_only=True)
    origin=interpolate_position(truth,event["lidar_origin_ns"])
    with TemporaryDirectory(prefix="inspection-stop-trace-") as temp:
        local=Path(temp)/"flight.ulg"
        shutil.copyfile(args.run/"flight.ulg",local)
        log=ULog(str(local),["trajectory_setpoint","vehicle_local_position"])
    trajectory=log.get_dataset("trajectory_setpoint").data
    estimate=log.get_dataset("vehicle_local_position").data
    rows=[]
    for offset_ms in (-300,-100,-20,0,20,100,200,500,1000,1500,2000,2500,3000):
        stamp=command+offset_ms*1000
        a=max(0,bisect_right(trajectory["timestamp"],stamp)-1)
        b=max(0,bisect_right(estimate["timestamp_sample"],stamp)-1)
        actual=interpolate_position(truth,stamp*1000)
        actual_ned=ned_delta(tuple(p-o for p,o in zip(actual,origin,strict=True)))
        velocity=float(trajectory["velocity[0]"][a])
        rows.append(dict(relative_sim_s=offset_ms/1000,actual_north_m=actual_ned[0],
            estimated_north_m=float(estimate["x"][b]),estimated_north_velocity_m_s=float(estimate["vx"][b]),
            trajectory_north_m=float(trajectory["position[0]"][a]),
            trajectory_north_velocity_m_s=velocity if math.isfinite(velocity) else None))
    with (args.output/"stop-trace.csv").open("w",newline="") as stream:
        writer=csv.DictWriter(stream,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    (args.output/"stop-trace.json").write_text(json.dumps(rows,indent=2)+"\n")
    print(json.dumps(rows,indent=2))


if __name__=="__main__": main()
