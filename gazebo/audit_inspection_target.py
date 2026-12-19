"""Read-only historical screening for the revised inspection benchmark.

This evaluator never connects to a vehicle, supplies planner inputs, rewrites
an old score, or recertifies an old flight. Reference geometry is scoring only.
"""
import argparse
import hashlib
import json
import math
import sys
from pathlib import Path
from statistics import median

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))

REFERENCE_CELLS=1788
TARGET_NUMERATOR=99
TARGET_DENOMINATOR=100
MINIMUM_CONFIRMED=(REFERENCE_CELLS*TARGET_NUMERATOR+TARGET_DENOMINATOR-1)//TARGET_DENOMINATOR


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def evaluate_summary(summary):
    final=summary.get("final")
    known_count=(type(final) is int and summary.get("reference")==REFERENCE_CELLS
                 and 0<=final<=REFERENCE_CELLS)
    target_met=(final*TARGET_DENOMINATOR>=REFERENCE_CELLS*TARGET_NUMERATOR) if known_count else None
    failures=[]
    unknown=[]
    for key,expected in (("passed",True),("landed_and_disarmed",True),
                         ("gps_fused",False),("lidar_continuous",True)):
        if key not in summary:
            unknown.append(key)
        elif summary[key] is not expected:
            failures.append(key)
    for key in ("false_free","unsafe_proposals"):
        value=summary.get(key)
        if not isinstance(value,list):
            unknown.append(key)
        elif value:
            failures.append(key)
    for key,minimum,maximum in (("min_clearance_m",.15,math.inf),("max_path_error_m",0,.15)):
        value=summary.get(key)
        if type(value) not in (int,float) or not math.isfinite(value):
            unknown.append(key)
        elif not minimum<=value<=maximum:
            failures.append(key)
    if summary.get("accepted_trial") is False:
        failures.append("accepted_trial")
    requested,completed=summary.get("requested_routes"),summary.get("completed_routes")
    if type(requested) is not int or type(completed) is not int or requested<=0:
        unknown.append("completed_and_requested_routes")
    elif completed!=requested:
        failures.append("completed_and_requested_routes")
    compatible=not failures and not unknown
    return dict(coverage_target_met=target_met,minimum_confirmed=MINIMUM_CONFIRMED,
        final_confirmed=final if known_count else None,
        current_coverage_pct=100*final/REFERENCE_CELLS if known_count else None,
        unconfirmed_reference_cells=REFERENCE_CELLS-final if known_count else None,
        original_score_passed=summary.get("passed"),
        target_and_original_score_passed=target_met is True and summary.get("passed") is True,
        supplied_summary_constraints_compatible=compatible,
        supplied_summary_failures=failures,missing_required_summary_evidence=unknown,
        revised_target_summary_screen_passed=target_met is True and compatible,
        recertified_flight=False,
        screening_scope="Saved summary only; does not re-audit raw flight, every hover, sensor exposure or landing coverage. Original acceptance remains unchanged.")


def map_history(run,reference):
    maps=[]
    for path in sorted(run.glob("handoff_map-*.json")):
        snapshot=json.loads(path.read_text())
        if "free" not in snapshot:
            continue
        maps.append(dict(checkpoint=path.name,time_ns=snapshot.get("time_ns"),
                         confirmed=len(set(map(tuple,snapshot["free"]))&reference)))
    eligible=[i for i,row in enumerate(maps) if row["confirmed"]>=MINIMUM_CONFIRMED]
    first=maps[eligible[0]] if eligible else None
    result=dict(saved_maps=len(maps),maps_at_or_above_target=len(eligible),first_qualifying_saved_map=first,
        dropped_below_target_after_first=any(r["confirmed"]<MINIMUM_CONFIRMED for r in maps[eligible[0]:]) if eligible else None,
        current_count_history=maps,
        interpretation="Recorded observations only. A qualifying intermediate map is not an early-stop flight or permission to feed reference counts into the planner.")
    if first and type(first["time_ns"]) is int and type(maps[-1]["time_ns"]) is int:
        result["recorded_sensor_time_after_first_qualifying_map_s"]=(maps[-1]["time_ns"]-first["time_ns"])/1e9
    return result


def main():
    from drone_inspection.multilevel import read_room,free_voxels
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root",type=Path,default=Path("output/gazebo"))
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    room,obstacles=read_room(Path("gazebo/worlds/partitioned_inspection.sdf"))
    reference=free_voxels(room,obstacles)
    assert len(reference)==REFERENCE_CELLS
    records=[]
    inputs={}
    files=sorted(args.root.glob("*/flight-summary.json"))
    for path in files:
        run=path.parent
        summary=json.loads(path.read_text())
        inputs[str(path)]=digest(path)
        record=dict(run=run.name,**evaluate_summary(summary),history=map_history(run,reference))
        source=run/"source-hashes.json"
        record["production_source_manifest_sha256"]=digest(source) if source.exists() else None
        report_path=run/"leg_report.json"
        if report_path.exists():
            report=json.loads(report_path.read_text())
            handoffs=report.get("registered_sortie",{}).get("handoffs",[])
            times=sorted(h["mapping_and_planning_wall_s"] for h in handoffs if "mapping_and_planning_wall_s" in h)
            if times:
                record["mapping_planning_wall_s"]=dict(samples=len(times),median=median(times),
                    p95_nearest_rank=times[math.ceil(.95*len(times))-1],maximum=max(times))
        records.append(record)
    assert all(digest(Path(path))==value for path,value in inputs.items())
    result=dict(scoring_only=True,historical_scores_rewritten=False,airborne_runs=0,
        fixed_reference_cells=REFERENCE_CELLS,target_fraction=[TARGET_NUMERATOR,TARGET_DENOMINATOR],
        minimum_current_confirmed=MINIMUM_CONFIRMED,maximum_unconfirmed_cells=REFERENCE_CELLS-MINIMUM_CONFIRMED,
        minimum_confirmed_volume_m3=MINIMUM_CONFIRMED*.125,reference_volume_m3=REFERENCE_CELLS*.125,
        discovery_rule="All */flight-summary.json present under the selected root; excludes flights without saved summaries and is not a complete mission ledger.",
        saved_summaries=len(records),coverage_target_met=sum(r["coverage_target_met"] is True for r in records),
        target_and_original_score_passed=sum(r["target_and_original_score_passed"] for r in records),
        revised_target_summary_screen_passed=sum(r["revised_target_summary_screen_passed"] for r in records),
        consistency_demonstrated=False,
        consistency_reason="Historical development flights used changing software, routes and mission configurations; they are not a preregistered repeatability batch.",
        input_summary_sha256=inputs,runs=records)
    (args.output/"target-audit.json").write_text(json.dumps(result,indent=2)+"\n")
    print(json.dumps({k:v for k,v in result.items() if k not in ("runs","input_summary_sha256")},indent=2))


if __name__=="__main__":
    main()
