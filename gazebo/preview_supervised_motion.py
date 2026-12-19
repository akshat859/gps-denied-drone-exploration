"""Offline estimated-pose preview of the mapped envelope for a bounded probe."""
import argparse
import hashlib
import json
import shutil
import sys
from bisect import bisect_left
from pathlib import Path
from tempfile import TemporaryDirectory

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from drone_inspection.registered_handoff import build_snapshot,leg_envelope_confirmed
from drone_inspection.frontier_3d import swept_cells,landing_cells
from drone_inspection.gps_free_map import ENVELOPE_RADIUS_M
from drone_inspection.px4_pose_trial import px4_orientation
from drone_inspection.sitl_route import ned_delta
from drone_inspection.replay import timestamp_ns
from drone_inspection.multilevel import read_room,free_voxels
from drone_inspection.vertical_trial import clearance_bound
from drone_inspection.planned_leg import landing_column_clear


def nearest(times,value):
    i=bisect_left(times,value)
    options=[j for j in (i-1,i) if 0<=j<len(times)]
    return min(options,key=lambda j:abs(int(times[j])-value))


def main():
    from pyulog import ULog
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run",type=Path)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    events=json.loads((args.run/"hover_events.json").read_text())
    handoff=events["lifecycle_hover"]["clean_hold_end_ns"]
    origin=(8.65,6.10,0.)
    with TemporaryDirectory(prefix="inspection-motion-preview-") as temp:
        scratch=Path(temp)
        shutil.copyfile(args.run/"flight.ulg",scratch/"flight.ulg")
        log=ULog(str(scratch/"flight.ulg"),["vehicle_local_position","vehicle_attitude"])
        local=log.get_dataset("vehicle_local_position").data
        attitude=log.get_dataset("vehicle_attitude").data
        lt=local["timestamp_sample"]
        at=attitude.get("timestamp_sample",attitude["timestamp"])
        poses=[]
        max_pose_skew=0
        max_attitude_skew=0
        with (args.run/"scans.jsonl").open() as stream:
            for line in stream:
                if not line.endswith("\n"): break
                message=json.loads(line)
                stamp=timestamp_ns(message)
                if not events["climb_start_ns"]<=stamp<handoff: continue
                i=nearest(lt,stamp//1000)
                j=nearest(at,stamp//1000)
                if max(abs(int(lt[i])*1000-stamp),abs(int(at[j])*1000-stamp))>20_000_000: continue
                max_pose_skew=max(max_pose_skew,abs(int(lt[i])*1000-stamp))
                max_attitude_skew=max(max_attitude_skew,abs(int(at[j])*1000-stamp))
                position=tuple(float(local[k][i]) for k in "xyz")
                q=tuple(float(attitude[f"q[{k}]"][j]) for k in range(4))
                poses.append((stamp,tuple(p+o for p,o in zip(ned_delta(position),origin,strict=True)),px4_orientation(q)))
        i=nearest(lt,handoff//1000)
        j=nearest(at,handoff//1000)
        start=tuple(p+o for p,o in zip(ned_delta(tuple(float(local[k][i]) for k in "xyz")),origin,strict=True))
        q=tuple(float(attitude[f"q[{k}]"][j]) for k in range(4))
        poses.append((handoff,start,px4_orientation(q)))
        request=dict(handoff_ns=handoff,climb_start_ns=events["climb_start_ns"],poses=poses,
            launch_origin_enu_m=origin,propose_route=False,remaining_route_sections=1,full_route=True,
            neighboring_tiles=True,repair_grazing=True,repair_walls=True,reconfirm_conflicts=True,
            global_view_planner=False,use_heading_prior=True)
        (args.output/"handoff_request.json").write_text(json.dumps(request)+"\n")
        snapshot=build_snapshot(args.output,scratch,scan_file=args.run/"scans.jsonl")
        (args.output/"handoff_map.json").write_text(json.dumps(snapshot,indent=2)+"\n")
    free=set(map(tuple,snapshot.get("free",())))
    end=(start[0],start[1]+.5,start[2])
    path=(start,end)
    flight=swept_cells(*path,ENVELOPE_RADIUS_M)
    descent=landing_cells(*path,ENVELOPE_RADIUS_M)
    # Scene geometry enters only this separate offline evaluator.
    room,obstacles=read_room(Path("gazebo/worlds/partitioned_inspection.sdf"))
    reference=free_voxels(room,obstacles)
    result=dict(offline_preview_only=True,live_pose_pairing_reproduced_exactly=False,
        pose_source="nearest logged PX4 local position and attitude, not Gazebo truth",
        maximum_pose_pair_skew_ns=max_pose_skew,maximum_attitude_pair_skew_ns=max_attitude_skew,
        handoff_ns=handoff,paired_pose_records=len(poses),start_enu_m=start,end_enu_m=end,
        envelope_radius_m=ENVELOPE_RADIUS_M,source_mapping_scans=snapshot.get("scans"),
        confirmed_free_cells=len(free),fixed_reference_denominator=len(reference),
        mapped_envelope_and_descent_confirmed=leg_envelope_confirmed(path,free),
        missing_flight_cells=sorted(flight-free),missing_descent_cells=sorted(descent-free),
        false_free_cells=sorted(free-reference),offline_proposed_extra_clearance_m=clearance_bound(path,room,obstacles),
        offline_descent_clear=landing_column_clear(path,obstacles),
        input_sha256={name:hashlib.sha256((args.run/name).read_bytes()).hexdigest() for name in ("flight.ulg","scans.jsonl","hover_events.json")},
        qualification="proposal preview, not a live map, new flight or coverage score")
    (args.output/"preview.json").write_text(json.dumps(result,indent=2)+"\n")
    print(json.dumps(result,indent=2))


if __name__=="__main__": main()
