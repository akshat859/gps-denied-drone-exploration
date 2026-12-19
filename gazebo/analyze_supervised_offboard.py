"""Audit the predeclared unarmed offboard command-path batch, including failures."""
import argparse
import csv
import json
import re
import sys
import traceback
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from gazebo.analyze_imu_delivery import analyze
from gazebo.analyze_live_supervisor import stats
from gazebo.analyze_relay_trace import transactions,explain_omission
from gazebo.live_imu_supervisor import parse_line


def read(path): return json.loads(path.read_text())


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("captures",type=Path)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    protocol=read(args.captures/"declared-protocol.json")
    results={}
    for case in protocol["case_durations_sim_s"]:
        folder=args.captures/case
        output=args.output/case
        try:
            raw=analyze(folder,output)
        except (AssertionError,KeyError,FileNotFoundError) as error:
            output.mkdir(exist_ok=True)
            result=dict(case=case,qualification_passed=False,failed_checks=["complete_raw_capture_required"],
                analysis_error=repr(error),traceback=traceback.format_exc(),raw_log_checks=None)
            results[case]=result
            (output/"qualification.json").write_text(json.dumps(result,indent=2)+"\n")
            print(json.dumps({k:v for k,v in result.items() if k!="traceback"}),flush=True)
            continue
        supervisor=read(folder/"live-supervisor.json")
        observer=read(folder/"offboard-observer.json")
        transport=read(folder/"offboard-transport.json")
        events=read(folder/"capture-events.json")
        timeline=[json.loads(line) for line in (folder/"live-events.jsonl").read_text().splitlines()]
        telemetry=[json.loads(line) for line in (folder/"live-telemetry.jsonl").read_text().splitlines()]
        native=[line.strip() for line in (folder/"px4.log").read_text().splitlines() if "SUPERVISOR," in line]
        assert native==[r["record"] for r in telemetry]
        activation=next(r["observed_host_ns"] for r in timeline if r["kind"]=="study_activated")
        end=next(r["observed_host_ns"] for r in timeline if r["kind"]=="study_window_closed")
        active=[r for r in telemetry if activation<=r["processed_host_ns"]<=end and not r["suppressed"]]
        latencies=[r["processed_host_ns"]-parse_line(r["record"])[1][0] for r in active]
        assert all(v>=0 for v in latencies)
        checks={}
        def check(name,value): checks[name]=bool(value)
        check("raw_unarmed_and_landed",raw["all_recorded_states_unarmed"] and raw["landed_throughout_window"])
        check("zero_arming_commands",events["arming_commands_sent"]==0 and not transport["arming_allowed"])
        audit=supervisor.get("audit_writer")
        check("no_observer_or_io_errors",not supervisor["reader_or_worker_errors"] and not supervisor["queue_overflow"] and not transport["errors"] and not (audit and audit["failed"]))
        if audit:
            check("asynchronous_audit_fully_preserved",audit["records_enqueued"]==audit["records_written"]==len(telemetry)+len(timeline) and audit["writer_thread_stopped"])
        check("native_and_mavlink_reset_baselines_agree",supervisor["last_native_reset"]==supervisor["last_mavlink_reset"])
        check("logged_raw_rows_have_unique_exact_matches",not raw["ulog_dropouts"] and not raw["gazebo_imu"]["sequence_gaps"] and all(not r["anomalies"] and not r["unmatched"] and not r["ambiguous"] for r in raw["raw"].values()))
        raw_deficit={name:raw["gazebo_imu"]["messages_in_window"]-r["unique_exact_matches"] for name,r in raw["raw"].items()}
        if case!="owned_px4_exit": check("full_study_source_present_in_raw",not any(raw_deficit.values()))
        check("no_oversized_integrations",all(not r["oversized_intervals"] for r in raw["integrated"].values()))
        check("inherited_pump_used",observer["inherited_hover_pump_exercised"] and transport["messages_sent"].get("set_position_target_local_ned_send",0)>0)
        if case=="clean":
            check("clean_remains_open",supervisor["state"]==transport["qualification"]=="OPEN" and not supervisor["faults"])
            check("no_stop_command",transport["stop_request"] is None and not transport["messages_sent"].get("supervisor_land",0))
        else:
            request=transport["stop_request"]
            attempt=transport["stop_attempt"]
            check("fault_latched",supervisor["state"]==transport["qualification"]=="LATCHED")
            check("one_stop_command",len(supervisor["stop_actions"])==1 and transport["messages_sent"].get("supervisor_land",0)==1)
            check("no_mission_write_after_inhibition",request is not None and (transport["last_mission_send_host_ns"] is None or transport["last_mission_send_host_ns"]<=request["enqueued_host_ns"]))
            check("new_route_entries_inhibited",observer["route_entries_rejected"]>0)
            check("dispatch_within_declared_limit",attempt is not None and "detection_to_land_api_ms" in transport and 0<=transport["detection_to_land_api_ms"]<protocol["detection_to_land_api_limit_wall_ms"])
            if case!="owned_px4_exit":
                ack=transport["land_ack"]
                check("ack_accepted_within_declared_limit",ack is not None and ack["result"]==protocol["ack_result_required"] and 0<=transport.get("land_api_to_ack_ms",float("inf"))<protocol["land_api_to_ack_limit_wall_ms"])
                states=[r["state"] for r in timeline if r["kind"]=="supervisor_state"]
                latch=states.index("LATCHED") if "LATCHED" in states else len(states)
                check("latch_not_cleared_after_recovery",latch<len(states) and all(v=="LATCHED" for v in states[latch:]))
                later=[r for r in telemetry if r["processed_host_ns"]>supervisor["first_fault"]["observed_host_ns"]+1_000_000_000 and not r["suppressed"]]
                check("healthy_input_returned",any(parse_line(r["record"])[0]=="P" for r in later) and any(parse_line(r["record"])[0]=="V" and parse_line(r["record"])[1][2:4]==[0,0] for r in later))
            else:
                check("owned_process_exit_observed",events.get("expected_owned_px4_exit") and observer["owned_px4_exit_injected"] and supervisor["transport_ended"])
                check("exit_fault_reason_declared",supervisor["first_fault"]["reason"] in protocol["exit_fault_reasons"])
                check("no_ack_claim_after_controller_exit",transport["land_ack"] is None)
        if case=="diagnostic_silence":
            block=observer["main_loop_wait"]
            attempt=transport["stop_attempt"]
            ack=transport["land_ack"]
            check("watchdog_fired_during_main_loop_wait",block["start_host_ns"]<supervisor["first_fault"]["observed_host_ns"]<block["end_host_ns"])
            check("send_and_ack_during_main_loop_wait",attempt is not None and ack is not None and block["start_host_ns"]<attempt.get("api_completed_host_ns",0)<ack["received_host_ns"]<block["end_host_ns"])
            check("suppression_records_preserved",supervisor["suppressed_diagnostic_records"]==sum(r["suppressed"] for r in telemetry)>0)
            check("first_fault_matches_silence_injection",supervisor["first_fault"]["reason"] in ("input_silence","voter_silence"))
        if case=="native_fault":
            check("first_fault_matches_native_injection",supervisor["first_fault"]["reason"]=="native_sensor_invalid")
            delays=[(m[1],int(m[2])) for line in (folder/"px4.log").read_text().splitlines()
                    if (m:=re.search(r"RELAY_DELAY,([BE]),(\d+),",line))]
            check("first_fault_follows_native_delay",len(delays)==2 and supervisor["first_fault"].get("simulation_us",0)>=delays[1][1])
        if case=="owned_px4_exit":
            injection=next(r["observed_host_ns"] for r in timeline if r["kind"]=="owned_px4_exit_requested")
            check("first_fault_follows_process_exit_injection",supervisor["first_fault"]["observed_host_ns"]>=injection)
        missing=sorted(set(int(r["timestamp_us"]) for r in csv.DictReader((output/"vehicle_imu.csv").open()))-
                       set(int(r["timestamp_us"]) for r in csv.DictReader((output/"sensor_combined.csv").open())))
        groups=transactions((folder/"px4.log").read_text().splitlines())
        omissions=[explain_omission(t,groups) for t in missing]
        (output/"relay-omissions.json").write_text(json.dumps(omissions,indent=2)+"\n")
        if case=="native_fault":
            check("native_omissions_diagnosed",bool(omissions) and all(r["classification"]=="native_timeout_rejection" for r in omissions))
        elif case!="owned_px4_exit": check("native_estimator_delivery_complete",not missing)
        result=dict(case=case,checks=checks,qualification_passed=all(checks.values()),failed_checks=[k for k,v in checks.items() if not v],
            final_state=supervisor["state"],first_fault=supervisor["first_fault"],faults=supervisor["faults"],
            active_native_to_supervisor=stats(latencies),native_omitted_packets=len(missing),
            source_rows_absent_from_raw_ulog=raw_deficit,
            active_native_to_pipe_reader=stats([r["received_host_ns"]-parse_line(r["record"])[1][0] for r in active]),
            active_pipe_reader_to_supervisor=stats([r["processed_host_ns"]-r["received_host_ns"] for r in active]),
            audit_writer=supervisor.get("audit_writer"),
            command_dispatch_ms=transport.get("detection_to_land_api_ms"),command_api_to_ack_ms=transport.get("land_api_to_ack_ms"),
            ack_result=transport["land_ack"]["result"] if transport["land_ack"] else None,
            ground_setpoint_commands=transport["messages_sent"].get("set_position_target_local_ned_send",0),
            route_entries_rejected=observer["route_entries_rejected"],main_loop_wait=observer["main_loop_wait"],
            raw_log_checks=raw)
        results[case]=result
        (output/"qualification.json").write_text(json.dumps(result,indent=2)+"\n")
        print(json.dumps({k:v for k,v in result.items() if k not in ("raw_log_checks","faults","checks")},indent=2),flush=True)
    comparison=dict(protocol=protocol,cases=results,all_declared_checks_passed=all(r["qualification_passed"] for r in results.values()),
        opt_in_offboard_adapter_connected=True,historical_runner_changed=False,arming_commands_sent=0,
        airborne_runs=0,airborne_landing_proven=False,clearance_pass_established=False,candidate_promoted=False,
        limitations="Unarmed command-path qualification only. API return is not UDP delivery; accepted ACKs separately establish command acceptance. Owned-controller exit has no landing ACK or physical recovery.")
    (args.output/"comparison.json").write_text(json.dumps(comparison,indent=2)+"\n")


if __name__=="__main__": main()
