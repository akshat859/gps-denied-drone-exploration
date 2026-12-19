"""Independent unarmed audit of native confirmation, command inhibition and clocks."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import shutil
import sys
from tempfile import TemporaryDirectory

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from gazebo.lifecycle_imu_audit import audit as audit_imu
from gazebo.native_clock_gate import NativeClockGate


def sha(path): return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    from pyulog import ULog
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run",type=Path)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    shutil.copyfile(Path(__file__),args.output/Path(__file__).name)
    capture=args.run/"capture"
    gate=json.loads((capture/"clock-command-gate.json").read_text())
    transport=json.loads((capture/"offboard-transport.json").read_text())
    observer=json.loads((capture/"live-supervisor.json").read_text())
    events=[json.loads(line) for line in (capture/"live-events.jsonl").read_text().splitlines()]
    telemetry=[json.loads(line) for line in (capture/"live-telemetry.jsonl").read_text().splitlines()]
    clocks=json.loads((capture/"native-clock-records.json").read_text())
    inputs=[capture/p for p in ("flight.ulg","clock-command-gate.json","offboard-transport.json","live-supervisor.json",
        "live-events.jsonl","live-telemetry.jsonl","native-clock-records.json","px4.log","gazebo-imu.log")]
    hashes={str(p):sha(p) for p in inputs}
    checks={}
    def check(name,value): checks[name]=bool(value)
    raw=(capture/"px4.log").read_text().splitlines()
    check("all_native_clock_records_preserved",[line.strip() for line in raw if "CLOCKSYNC," in line]==[r["record"] for r in clocks])
    check("all_imu_diagnostics_preserved",[line.strip() for line in raw if "SUPERVISOR," in line]==[r["record"] for r in telemetry])
    writer=observer["audit_writer"]
    check("async_audit_drained",not writer["failed"] and writer["records_enqueued"]==writer["records_written"]==len(events)+len(telemetry))
    check("workers_and_transport_healthy",not observer["reader_or_worker_errors"] and not transport["errors"] and not gate["clock_reader_errors"] and not gate["restart_errors"])
    check("single_mavlink_writer",transport["single_io_owner"])
    activated=next(r for r in events if r["kind"]=="study_activated")
    closed=next(r for r in events if r["kind"]=="study_window_closed")
    with TemporaryDirectory(prefix="inspection-native-clock-gate-") as temp:
        local=Path(temp)/"flight.ulg"; shutil.copyfile(capture/"flight.ulg",local)
        log=ULog(str(local),["vehicle_status","vehicle_visual_odometry","timesync_status",
            "sensor_accel","sensor_gyro","vehicle_imu","sensor_combined"])
    status=log.get_dataset("vehicle_status").data
    check("never_armed",not transport["arming_allowed"] and not gate["arming_allowed"] and not any(status["arming_state"]==2))
    check("no_native_log_dropouts",not log.dropouts)
    imu_folder=args.output/"imu-audit"; imu_folder.mkdir()
    imu=audit_imu(log,capture,imu_folder,activated["simulation_ms"]*1000,closed["simulation_ms"]*1000)
    check("complete_raw_and_integrated_imu",imu["original_raw_and_integrated_checks_passed"])
    native=[]
    for row in clocks:
        fields=list(map(int,re.search(r"CLOCKSYNC,S,([-0-9,]+)",row["record"])[1].rstrip(",").split(",")))
        native.append(dict(sent=fields[0],session=fields[1],native=fields[2],remote=fields[3],sequence=fields[4],
            converged=fields[5],offset=fields[6],rtt=fields[7],received=row["host_ns"],suppressed=row["suppressed"]))
    mission=gate["wire_mission"]
    check("mission_gate_opened",gate["first_open_sim_ms"] is not None and len(mission)>=10)
    check("native_confirmation_before_each_mission_write",bool(mission) and all(r["qualification"]=="OPEN"
        and r["native"]["confirmed"] and not r["native"]["fault"] and r["native"]["sequence"]>=500
        and 0<=r["host_ns"]-r["native"]["sent_ns"]<=100_000_000 for r in mission))
    check("independent_imu_gate_before_mission",bool(mission) and all(r["host_ns"]>=activated["observed_host_ns"] for r in mission))
    wire=gate["wire_poses"]
    odometry=log.get_dataset("vehicle_visual_odometry").data
    by_tag={round(r["x"]*10000):r for r in wire}
    matched={}
    for i,x in enumerate(odometry["position[0]"]):
        tag=round(float(x)*10000)
        if tag not in by_tag: continue
        row=by_tag[tag]
        if tag in matched or abs(row["x"]-float(x))>1e-7: raise RuntimeError("duplicate or ambiguous odometry tag")
        sample=int(odometry["timestamp_sample"][i]); publication=int(odometry["timestamp"][i])
        matched[tag]=dict(**row,native_sample_us=sample,native_publication_us=publication,
            conversion_error_us=sample-(row["input_sample_us"]-5000000),native_age_us=publication-sample)
    check("all_transmitted_pose_packets_matched",len(wire)>=30 and set(matched)==set(by_tag) and len(by_tag)==len(wire))
    check("pose_time_preserved",bool(matched) and all(abs(r["conversion_error_us"])<=8000 and r["native_age_us"]>=0 for r in matched.values()))
    check("native_confirmation_before_pose_feed",bool(wire) and all(r["native_confirmed"] and r["native_sequence"]>=500 for r in wire))
    request=transport["stop_request"]
    if gate["case"]=="clean":
        # Native confirmation processing deliberately ends at study closure;
        # the unscored one-second logging tail can therefore label transport WARMUP.
        native_at_close=NativeClockGate(); native_at_close.view=gate["native_view"]
        source_clock=[json.loads(line) for line in (capture/"peer-clock.jsonl").read_text().splitlines()]
        before_close=[r for r in source_clock if r["host_ns"]<=closed["observed_host_ns"] and not r["suppressed"]]
        source_fresh=bool(before_close and closed["observed_host_ns"]-before_close[-1]["host_ns"]<=100_000_000)
        check("clean_stays_open",request is None and not observer["faults"]
            and native_at_close.ready(closed["observed_host_ns"]) and source_fresh
            and gate["source_view"]["first_fault"] is None)
    else:
        expected="native_clock_silence" if gate["case"]=="native_confirmation_silence" else "clock_transport_closed"
        check("expected_fault_first",request is not None and request["reason"]==expected)
        if request is not None:
            fault_time=request["detected_host_ns"]
            check("mission_writes_cease_before_inhibition",all(r["host_ns"]<=transport["stop_request"]["enqueued_host_ns"] for r in mission))
            check("no_pose_feed_after_latch",all(r["send_host_ns"]<=transport["stop_request"]["enqueued_host_ns"] for r in wire))
            check("prior_imu_fault_not_masked",observer["first_fault"] is None or observer["first_fault"]["observed_host_ns"]>=fault_time)
            check("latched_and_route_entries_blocked",transport["qualification"]=="LATCHED" and gate["route_rejections"]>5)
            check("one_accepted_stop",transport["messages_sent"].get("supervisor_land")==1 and transport["land_ack"] is not None and transport["land_ack"]["result"]==0)
            check("stop_dispatch_within_50ms",transport.get("detection_to_land_api_ms",1e9)<=50)
            check("accepted_ack_within_500ms",transport.get("land_api_to_ack_ms",1e9)<=500)
            if gate["case"]=="native_confirmation_silence":
                suppressed=[r for r in native if r["suppressed"]]
                previous=[r for r in native if r["received"]<gate["injection"]["start_host_ns"] and not r["suppressed"] and r["rtt"]<10000]
                check("native_only_feed_loss_injected",bool(suppressed) and bool(previous))
                if previous: check("native_silence_observed_by_270ms",250_000_000<fault_time-previous[-1]["received"]<=270_000_000)
                check("healthy_native_recovery_stays_inhibited",sum(not r["suppressed"] and r["received"]>gate["injection"]["end_host_ns"] and r["converged"] for r in native)>=50)
            else:
                replacement=gate["injection"].get("replacement_started_host_ns")
                healthy=[json.loads(line) for line in (capture/"peer-clock.jsonl").read_text().splitlines()]
                check("actual_owned_reader_restarted",replacement is not None and (capture/"clock-reader-generation-1/peer-clock.jsonl").exists())
                check("healthy_replacement_cannot_reopen",replacement is not None and sum(r["host_ns"]>replacement for r in healthy)>=50)
    check("inputs_unchanged",all(sha(Path(p))==h for p,h in hashes.items()))
    result=dict(unarmed_command_gate_qualified=all(checks.values()),checks=checks,failed_checks=[k for k,v in checks.items() if not v],
        case=gate["case"],wire_pose_packets=len(wire),matched_pose_packets=len(matched),mission_writes=len(mission),
        maximum_abs_pose_conversion_error_us=max((abs(r["conversion_error_us"]) for r in matched.values()),default=None),
        native_sessions=sorted({r["session"] for r in native}),first_stop=request,
        transport_label_after_capture=transport["qualification"],
        detection_to_land_api_ms=transport.get("detection_to_land_api_ms"),ack_ms=transport.get("land_api_to_ack_ms"),
        imu_audit=imu,source_hashes=hashes,airborne_qualified=False,coverage_flight=False,
        limitations="Unarmed inherited setpoint and route-entry tests with synthetic poses. No actual arming request, navigation-accuracy, airborne stopping or invalid-navigation recovery qualification. Actual clock-reader restart is tested; native process session-change handling remains unit-tested.")
    (args.output/"matched-poses.json").write_text(json.dumps(list(matched.values()),indent=2)+"\n")
    (args.output/"qualification.json").write_text(json.dumps(result,indent=2)+"\n")
    print(json.dumps({k:v for k,v in result.items() if k not in ("imu_audit","source_hashes")},indent=2))


if __name__=="__main__": main()
