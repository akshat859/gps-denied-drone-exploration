"""Independently score geometry clearance in already identified settled windows."""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from drone_inspection.clearance import read_trajectory
from drone_inspection.multilevel import read_room
from drone_inspection.vertical_trial import clearance_bound, TRACKING_RESERVE_M


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run",type=Path)
    parser.add_argument("windows",type=Path)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    assert not args.output.exists()
    windows=json.loads(args.windows.read_text())
    trajectory=read_trajectory(args.run/"poses.jsonl",complete_lines_only=True)
    room,obstacles=read_room(Path("gazebo/worlds/partitioned_inspection.sdf"))
    results=[]
    for row in windows["details"]:
        if row["passed"] is None:
            continue
        points=[(t,p) for t,p in trajectory if row["settled_start_ns"]<=t<=row["end_ns"]]
        assert points
        stamp,point=min(points,key=lambda pair:clearance_bound((pair[1],pair[1]),room,obstacles))
        clearance=clearance_bound((point,point),room,obstacles)
        results.append(dict(start_ns=row["settled_start_ns"],end_ns=row["end_ns"],
                            target_ned_m=row["target_ned_m"],minimum_clearance_m=clearance,
                            minimum_timestamp_ns=stamp,minimum_world_position_m=point,
                            passed=clearance>=TRACKING_RESERVE_M))
    result=dict(scoring_only=True,run=str(args.run),original_flight_score_unchanged=True,
                interval_definition=windows["interval_source"]+" after recorded settling",
                windows=len(results),required_extra_clearance_m=TRACKING_RESERVE_M,
                minimum_extra_clearance_m=min(r["minimum_clearance_m"] for r in results),
                failed_windows=[r for r in results if not r["passed"]],details=results,
                note="Additional independent hover-clearance audit. A passed position-deviation check does not imply the clearance check passes.")
    args.output.write_text(json.dumps(result,indent=2)+"\n")
    print(json.dumps({k:v for k,v in result.items() if k!="details"},indent=2))


if __name__=="__main__":
    main()
