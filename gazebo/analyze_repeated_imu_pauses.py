"""Audit repeated unarmed pauses using source matches and actual subscriber traces."""
import argparse
import csv
import json
import sys
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from gazebo.analyze_imu_delivery import analyze
from gazebo.analyze_imu_queue_variants import trace_analysis


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("captures",type=Path)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--candidate-capture",type=Path)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    results={}
    for label in ("baseline8","ordered64"):
        capture=args.candidate_capture if label=="ordered64" and args.candidate_capture else args.captures/label
        out=args.output/label
        log=analyze(capture,out)
        trace=trace_analysis(capture,out,trace_start_us=35_000_000,trace_end_us=75_000_000)
        events=json.loads((capture/"capture-events.json").read_text())
        assert len(events["stall_markers"])==5
        per_pause=[]
        gyro=list(csv.DictReader((out/"trace-G.csv").open()))
        ekf=list(csv.DictReader((out/"trace-E.csv").open()))
        for marker in events["stall_markers"]:
            start=marker["last_attitude_sim_ms"]*1000
            window=[r for r in ekf if start<=int(r["receipt_us"])<=start+2_000_000]
            assert window
            per_pause.append(dict(requested_pause_wall_ms=marker["requested_stall_wall_ms"],
                measured_pause_wall_ms=1000*(marker["host_monotonic_after"]-marker["host_monotonic_before"]),
                pause_marker_sim_us=start,
                gyro_generation_gap_events=sum(int(r["generation_increment"])!=1 for r in gyro
                    if start<=int(r["receipt_us"])<=start+2_000_000),
                maximum_ekf_accel_dt_us=max(int(r["accel_dt_us"]) for r in window),
                maximum_ekf_gyro_dt_us=max(int(r["gyro_dt_us"]) for r in window),
                oversized_ekf_inputs=sum(max(int(r["accel_dt_us"]),int(r["gyro_dt_us"]))>20_000 for r in window)))
        results[label]=dict(log=log,subscriber_trace=trace,pauses=per_pause)
        print(json.dumps(dict(variant=label,complete_trace=trace["complete_ordered_4ms_delivery_in_trace"],pauses=per_pause)),flush=True)
    candidate=results["ordered64"]
    passed=(candidate["subscriber_trace"]["complete_ordered_4ms_delivery_in_trace"]
            and all(v["oversized_intervals"]==0 for v in candidate["log"]["integrated"].values()))
    result=dict(unarmed_only=True,candidate_timing_passed=passed,candidate_promoted=False,
        clearance_pass_established=False,airborne_runs=0,
        baseline_fault_reproduced=any(p["oversized_ekf_inputs"] for p in results["baseline8"]["pauses"]),
        results=results)
    (args.output/"comparison.json").write_text(json.dumps(result,indent=2)+"\n")
    print(json.dumps({k:v for k,v in result.items() if k!="results"},indent=2))


if __name__=="__main__":
    main()
