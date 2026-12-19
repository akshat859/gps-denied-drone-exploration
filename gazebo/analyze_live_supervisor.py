"""Audit live diagnostic decisions, host-clock latency and unarmed command ACKs."""
import argparse
import hashlib
import json
import math
import sys
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from gazebo.analyze_imu_delivery import analyze
from gazebo.live_imu_supervisor import parse_line


def stats(values):
    values=sorted(values)
    assert values
    return dict(samples=len(values),median_ms=values[len(values)//2]/1e6,
        p95_ms=values[max(0,math.ceil(.95*len(values))-1)]/1e6,maximum_ms=values[-1]/1e6)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("captures",type=Path)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    result={}
    for case in ("clean","native_fault","diagnostic_silence"):
        capture=args.captures/case
        log=analyze(capture,args.output/case)
        report=json.loads((capture/"live-supervisor.json").read_text())
        events=[json.loads(line) for line in (capture/"live-events.jsonl").read_text().splitlines()]
        telemetry=[json.loads(line) for line in (capture/"live-telemetry.jsonl").read_text().splitlines()]
        native=[line.strip() for line in (capture/"px4.log").read_text().splitlines() if "SUPERVISOR," in line]
        assert native==[r["record"] for r in telemetry]
        assert not report["reader_or_worker_errors"] and not report["queue_overflow"]
        activation=next(r["observed_host_ns"] for r in events if r["kind"]=="study_activated")
        closed=next(r["observed_host_ns"] for r in events if r["kind"]=="study_window_closed")
        active=[r for r in telemetry if activation<=r["processed_host_ns"]<=closed and not r["suppressed"]]
        delivery=[r["processed_host_ns"]-parse_line(r["record"])[1][0] for r in active]
        read=[r["received_host_ns"]-parse_line(r["record"])[1][0] for r in active]
        assert all(v>=0 for v in delivery+read)
        ack=report["land_ack"]
        command=report["land_request"]
        outcome=dict(state=report["state"],fault_reasons=list(report["faults"]),first_fault=report["first_fault"],
            qualified_packet_records=report["packet_records"],qualified_voter_records=report["voter_records"],
            native_reset_counter=report["last_native_reset"],mavlink_reset_counter=report["last_mavlink_reset"],
            odometry_records=report["odometry_records"],active_native_to_supervisor=stats(delivery),
            active_native_to_pipe_reader=stats(read),stop_requests=len(report["stop_actions"]),
            land_command_sent=command is not None,land_ack_result=ack["result"] if ack else None,
            land_command_accepted=bool(ack and ack["result"]==0),
            diagnostic_ticks_before_fault=report["diagnostic_work_ticks"],
            diagnostic_ticks_inhibited=report["work_ticks_inhibited_after_latch"],
            suppressed_records=report["suppressed_diagnostic_records"],unarmed_only=True,
            airborne_landing_proven=False,raw_log_checks=log)
        if command:
            outcome["detection_to_unarmed_command_ms"]=(command["sent_host_ns"]-command["request"]["detected_host_ns"])/1e6
        if command and ack:
            outcome["unarmed_command_to_ack_ms"]=(ack["received_host_ns"]-command["sent_host_ns"])/1e6
        if report["first_fault"] and "source_host_ns" in report["first_fault"]:
            outcome["native_fault_to_detection_ms"]=(report["first_fault"]["observed_host_ns"]-report["first_fault"]["source_host_ns"])/1e6
        result[case]=outcome
        print(json.dumps({k:v for k,v in outcome.items() if k!="raw_log_checks"},indent=2),flush=True)
    summary=dict(live_diagnostic_only=True,airborne_runs=0,production_controller_connected=False,
        candidate_promoted=False,clearance_pass_established=False,
        clean_open=result["clean"]["state"]=="OPEN",
        native_fault_latched=result["native_fault"]["state"]=="LATCHED",
        silence_fault_latched=result["diagnostic_silence"]["state"]=="LATCHED",cases=result)
    (args.output/"comparison.json").write_text(json.dumps(summary,indent=2)+"\n")


if __name__=="__main__": main()
