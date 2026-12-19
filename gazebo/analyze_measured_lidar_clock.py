"""Offline lineage, timing and fault audit for the measured LiDAR ground adapter."""
import argparse
from bisect import bisect_left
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
from drone_inspection.replay import timestamp_ns
from drone_inspection.sitl_route import ned_delta
from gazebo.lifecycle_imu_audit import audit as audit_imu
from gazebo.native_clock_gate import NativeClockGate


def read(path): return json.loads(path.read_text())
def sha(path):
    h=hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda:stream.read(1024*1024),b""): h.update(block)
    return h.hexdigest()


def main():
    from pyulog import ULog
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run",type=Path)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args(); args.output.mkdir(parents=True,exist_ok=False)
    shutil.copyfile(Path(__file__),args.output/Path(__file__).name)
    run=args.run
    capture=read(run/"capture-events.json")
    study=read(run/"measured-lidar-study.json")
    gate=read(run/"clock-command-gate.json")
    transport=read(run/"offboard-transport.json")
    observer=read(run/"live-supervisor.json")
    attempts=read(run/"measured-pose-attempts.json")
    events=[json.loads(line) for line in (run/"live-events.jsonl").read_text().splitlines()]
    checks={}
    def check(name,value): checks[name]=bool(value)
    check("capture_complete_without_controller_or_finalization_error",capture["completed"] and capture["controller_error"] is None and not capture.get("observer_finish_error") and capture["source_hashes_unchanged"])
    check("unarmed_source_not_synthetic",not study["synthetic_pose_feed"] and study["controller"]["sensor_source"]=="unchanged live LiDAR odometry" and not study["controller"]["ground_truth_read_online"])
    check("arming_disabled",not transport["arming_allowed"] and not capture["controller_armed_at_return"] and study["controller"]["arming_requests"]==0)
    check("workers_and_single_writer_healthy",transport["single_io_owner"] and not transport["errors"] and not observer["reader_or_worker_errors"] and not gate["clock_reader_errors"] and not gate["restart_errors"])
    logs=[]
    with TemporaryDirectory(prefix="inspection-measured-lidar-") as temp:
        for index,name in enumerate(capture["ulog_files"]):
            source=run/"ulog"/name
            copied=Path(temp)/f"{index}.ulg"; shutil.copyfile(source,copied)
            logs.append(ULog(str(copied),["vehicle_status","vehicle_visual_odometry","estimator_status_flags",
                "sensor_accel","sensor_gyro","vehicle_imu","sensor_combined","timesync_status"]))
    logs.sort(key=lambda log:log.start_timestamp)
    check("native_never_armed",bool(logs) and all(not any(log.get_dataset("vehicle_status").data["arming_state"]==2) for log in logs))
    check("no_native_log_dropouts",all(not log.dropouts for log in logs))
    gps_used=False
    for log in logs:
        flags=log.get_dataset("estimator_status_flags").data
        gps_used|=any(any(flags[k]) for k in ("cs_gnss_pos","cs_gnss_vel","cs_gps_hgt","cs_gnss_yaw"))
    check("gps_disabled_and_unfused",all(log.initial_parameters.get("EKF2_GPS_CTRL")==0 for log in logs) and not gps_used)
    scan_stamps=set()
    with (run/"scans.jsonl").open() as stream:
        for line in stream:
            if line.endswith("\n"): scan_stamps.add(timestamp_ns(json.loads(line))//1000)
    attempt_by_time={r["remote_sample_us"]:r for r in attempts}
    check("measured_acquisition_times_are_recorded_scan_times",bool(attempts) and all(r["acquisition_us"] in scan_stamps and r["remote_sample_us"]==r["acquisition_us"]+5000000 for r in attempts))
    wire=gate["wire_poses"]
    check("wire_pose_lineage_preserved",bool(wire) and all(r["input_sample_us"] in attempt_by_time
        and r["position_ned_m"]==attempt_by_time[r["input_sample_us"]]["position_ned_m"] for r in wire))
    check("native_confirmation_before_pose_writes",bool(wire) and all(r["native_confirmed"] and r["native_sequence"]>=500 for r in wire))
    expected=sorted((r["input_sample_us"]-5000000,r) for r in wire)
    times=[t for t,_ in expected]
    matched={}; ambiguous=0; untracked=0
    for log in logs:
        try: visual=log.get_dataset("vehicle_visual_odometry").data
        except (KeyError,IndexError): continue
        for i,stamp in enumerate(visual["timestamp_sample"]):
            stamp=int(stamp); j=bisect_left(times,stamp)
            candidates=[k for k in (j-1,j) if 0<=k<len(times) and abs(times[k]-stamp)<=8000
                and math.dist(expected[k][1]["position_ned_m"],tuple(float(visual[f"position[{a}]"][i]) for a in range(3)))<1e-6]
            if len(candidates)!=1: ambiguous+=len(candidates)>1; untracked+=not candidates; continue
            key=times[candidates[0]]
            if key in matched: raise RuntimeError("duplicate native pose matching one acquisition")
            row=expected[candidates[0]][1]
            matched[key]=dict(**row,acquisition_us=key,native_sample_us=stamp,native_publication_us=int(visual["timestamp"][i]),
                conversion_error_us=stamp-key,native_age_us=int(visual["timestamp"][i])-stamp)
    check("every_transmitted_measurement_matched_once",len(wire)>=30 and len(matched)==len(wire) and not ambiguous and not untracked)
    check("acquisition_time_preserved_within_8ms",bool(matched) and all(abs(r["conversion_error_us"])<=8000 for r in matched.values()))
    check("no_future_or_older_than_180ms_native_measurement",bool(matched) and all(0<=r["native_age_us"]<=180000 for r in matched.values()))
    truth=read_trajectory(run/"poses.jsonl",complete_lines_only=True)
    origin=interpolate_position(truth,study["controller"]["lidar_anchor_ns"])
    errors=[]
    for row in matched.values():
        point=interpolate_position(truth,row["acquisition_us"]*1000)
        if point is not None and origin is not None:
            errors.append(math.dist(row["position_ned_m"],ned_delta(tuple(a-b for a,b in zip(point,origin,strict=True)))))
    check("measured_pose_error_within_existing_150mm_limit",len(errors)==len(wire)>0 and max(errors)<=.15)
    activated=next(r for r in events if r["kind"]=="study_activated")
    closed=next(r for r in events if r["kind"]=="study_window_closed")
    end=closed["simulation_ms"]*1000
    if study["case"]=="native_restart": end=study["injection"]["simulation_ms"]*1000-4000
    imu_folder=args.output/"imu-audit"; imu_folder.mkdir()
    imu=audit_imu(logs[0],run,imu_folder,activated["simulation_ms"]*1000,end)
    check("raw_and_integrated_imu_complete_in_declared_epoch",imu["original_raw_and_integrated_checks_passed"])
    flags=logs[0].get_dataset("estimator_status_flags").data
    ev_end=study["injection"]["simulation_ms"]*1000-4000 if study["case"]!="clean" else end
    ev=[i for i,t in enumerate(flags["timestamp"]) if activated["simulation_ms"]*1000<=t<=ev_end]
    check("external_position_fused_before_fault",bool(ev) and all(flags["cs_ev_pos"][i] for i in ev))
    mission=gate["wire_mission"]
    check("measured_gate_opened_and_setpoint_path_exercised",study["first_open_sim_ms"] is not None and len(mission)>=10)
    check("native_and_imu_confirmation_before_mission",bool(mission) and all(r["native"]["confirmed"] and not r["native"]["fault"]
        and r["native"]["sequence"]>=500 and 0<=r["host_ns"]-r["native"]["sent_ns"]<=100000000
        and r["host_ns"]>=activated["observed_host_ns"] for r in mission))
    request=transport["stop_request"]
    if study["case"]=="clean":
        native=NativeClockGate(); native.view=gate["native_view"]
        check("clean_has_no_fault_through_study_close",request is None and not observer["faults"] and native.ready(closed["observed_host_ns"]) and gate["source_view"]["first_fault"] is None)
    else:
        check("fault_does_not_reopen",transport["qualification"]=="LATCHED" and study["controller"]["route_rejections"]>5)
        check("no_mission_or_pose_writes_after_inhibition",request is not None and all(r["host_ns"]<=request["enqueued_host_ns"] for r in mission)
            and all(r["send_host_ns"]<=request["enqueued_host_ns"] for r in wire))
        check("stop_api_within_existing_50ms_bound",transport.get("detection_to_land_api_ms",1e9)<=50)
        if study["case"]=="clock_rewind":
            injection=study["injection"]
            check("declared_guard_rewind_is_first_fault",request is not None and request["reason"]=="clock_rewind" and request["detected_host_ns"]>=injection["start_host_ns"])
            clocks=[json.loads(line) for line in (run/"peer-clock.jsonl").read_text().splitlines()]
            changed=[r for r in clocks if r["simulation_ns"]!=r["guard_simulation_ns"]]
            check("one_guard_rewind_actual_clock_unchanged",len(changed)==1 and changed[0]["simulation_ns"]-changed[0]["guard_simulation_ns"]==1000000000
                and all(b["simulation_ns"]>=a["simulation_ns"] for a,b in zip(clocks,clocks[1:])))
            check("healthy_clock_recovery_cannot_reopen",sum(r["host_ns"]>injection["guard_rewind_host_ns"] and r["simulation_ns"]==r["guard_simulation_ns"] for r in clocks)>=50)
            check("one_accepted_unarmed_land",transport["messages_sent"].get("supervisor_land")==1 and transport["land_ack"] is not None and transport["land_ack"]["result"]==0 and transport.get("land_api_to_ack_ms",1e9)<=500)
        else:
            restart=study["native_restart"]
            check("actual_owned_native_process_restarted",restart is not None and restart["old_pid"]!=restart["new_pid"] and len(logs)==2)
            check("native_loss_observed_before_replacement",request is not None and request["detected_host_ns"]>=study["injection"]["start_host_ns"]
                and request["reason"] in ("native_clock_transport_closed","native_clock_silence","input_silence","voter_silence","peer_silence"))
            check("replacement_native_alive_without_reopening",study["replacement_heartbeats"]>=2 and "SUPERVISOR,B," in (run/"px4-restart.log").read_text()
                and "attach to existing model" in (run/"px4-restart.log").read_text())
    inputs=[run/p for p in ("capture-events.json","measured-lidar-study.json","clock-command-gate.json","offboard-transport.json",
        "measured-pose-attempts.json","scans.jsonl","poses.jsonl","gazebo-imu.log","native-clock-records.json")]
    inputs += [run/"ulog"/name for name in capture["ulog_files"]]
    result=dict(unarmed_measured_lidar_qualified=all(checks.values()),checks=checks,failed_checks=[k for k,v in checks.items() if not v],
        case=study["case"],attempted_measurements=len(attempts),transmitted_measurements=len(wire),matched_measurements=len(matched),
        maximum_conversion_error_us=max((abs(r["conversion_error_us"]) for r in matched.values()),default=None),
        maximum_native_measurement_age_us=max((r["native_age_us"] for r in matched.values()),default=None),
        maximum_offline_lidar_pose_error_m=max(errors,default=None),mission_setpoints=len(mission),first_stop=request,
        detection_to_land_api_ms=transport.get("detection_to_land_api_ms"),ack_ms=transport.get("land_api_to_ack_ms"),
        imu_audit=imu,native_logs=len(logs),source_hashes={str(p):sha(p) for p in inputs},airborne_qualified=False,
        coverage_flight=False,world_clock_reset_tested=False,
        limitations="Static unarmed measured-LiDAR feed. Actual PX4 process restart is distinguished from one deliberately rewound guard observation; simulator/world time is not reset. No airborne motion, clock-loss landing or coverage qualification.")
    (args.output/"matched-measurements.json").write_text(json.dumps(list(matched.values()),indent=2)+"\n")
    (args.output/"qualification.json").write_text(json.dumps(result,indent=2)+"\n")
    print(json.dumps({k:v for k,v in result.items() if k not in ("imu_audit","source_hashes")},indent=2))


if __name__=="__main__": main()
