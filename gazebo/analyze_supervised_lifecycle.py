"""Independently score the supervised SITL lifecycle; retain partial failures."""
import argparse
import hashlib
import json
import math
import shutil
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from drone_inspection.clearance import read_trajectory
from drone_inspection.clearance import obstacle_distance,AIRFRAME_RADIUS_M
from drone_inspection.multilevel import read_room
from drone_inspection.gps_denied_hover import indices,interpolate_position,lidar_fix_errors
from drone_inspection.sitl_route import ned_delta
from drone_inspection.planned_leg import sampled_airframe_clearance
from gazebo.analyze_live_supervisor import stats
from gazebo.live_imu_supervisor import parse_line
from gazebo.lifecycle_imu_audit import audit as audit_imu


def read(path): return json.loads(path.read_text())


def declared_feed_silence(first,suppression,phase,allowed=("input_silence","voter_silence")):
    # Both streams are deliberately suppressed. The unchanged native monitor
    # can time out either one first because their last receipt times differ.
    return bool(first and suppression and "injection_ns" in phase
        and first["reason"] in allowed
        and suppression["start_host_ns"]<=first["observed_host_ns"]<=suppression["end_host_ns"])


def main():
    from pyulog import ULog
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run",type=Path)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--no-capture-qualification",action="store_true")
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    analysis_sources=[Path(__file__),Path("gazebo/lifecycle_imu_audit.py"),Path("drone_inspection/gps_denied_hover.py"),
        Path("drone_inspection/planned_leg.py"),Path("drone_inspection/clearance.py"),Path("drone_inspection/multilevel.py")]
    analysis_hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in analysis_sources}
    (args.output/"analysis-source-hashes.json").write_text(json.dumps(analysis_hashes,indent=2)+"\n")
    for p in analysis_sources:
        target=args.output/"analysis-source"/p.name
        target.parent.mkdir(parents=True,exist_ok=True)
        target.write_bytes(p.read_bytes())
    run=args.run
    capture=read(run/"capture-events.json")
    protocol=read(run/"declared-protocol.json")
    events=read(run/"hover_events.json") if (run/"hover_events.json").exists() else {}
    supervisor=read(run/"live-supervisor.json")
    transport=read(run/"offboard-transport.json")
    timeline=[json.loads(line) for line in (run/"live-events.jsonl").read_text().splitlines()]
    telemetry=[json.loads(line) for line in (run/"live-telemetry.jsonl").read_text().splitlines()]
    raw_native=[line.strip() for line in (run/"px4.log").read_text().splitlines() if "SUPERVISOR," in line]
    with TemporaryDirectory(prefix="inspection-lifecycle-analysis-") as scratch:
        local=Path(scratch)/"flight.ulg"
        shutil.copyfile(run/"flight.ulg",local)
        log=ULog(str(local))
    status=log.get_dataset("vehicle_status").data
    landed=log.get_dataset("vehicle_land_detected").data
    flags=log.get_dataset("estimator_status_flags").data
    local=log.get_dataset("vehicle_local_position").data
    visual=log.get_dataset("vehicle_visual_odometry").data if any(d.name=="vehicle_visual_odometry" for d in log.data_list) else None
    truth=read_trajectory(run/"poses.jsonl",complete_lines_only=True)
    room,obstacles=read_room(Path("gazebo/worlds/partitioned_inspection.sdf"))
    checks={}
    def check(name,value): checks[name]=bool(value)
    check("capture_completed",capture["completed"] and not capture.get("observer_finish_error") and not capture.get("transport_close_error"))
    check("source_fixed",capture["source_hashes_unchanged"])
    check("original_diagnostics_preserved",raw_native==[r["record"] for r in telemetry])
    audit=supervisor["audit_writer"]
    console_records = 0
    if capture.get('async_px4_console'):
        with (run / 'px4.log').open('rb') as console:
            console_records = sum(1 for _ in console)
    check("audit_fully_drained",not audit["failed"] and not audit["errors"]
          and audit.get("console_records_written",0)==console_records
          and audit["records_enqueued"]==audit["records_written"]==len(timeline)+len(telemetry)+console_records)
    check("no_transport_or_worker_errors",not transport["errors"] and not supervisor["reader_or_worker_errors"] and not supervisor["queue_overflow"])
    check("independent_reset_stream_received",supervisor["odometry_records"]>0 and supervisor["last_mavlink_reset"] is not None and supervisor["last_mavlink_reset"]==supervisor["last_native_reset"])
    ready_events=[r for r in timeline if r["kind"]=="independent_reset_stream_ready_before_startup"]
    check("arming_observed",any(status["arming_state"]==2) and supervisor["actual_arming_observed"])
    check("offboard_observed",any(status["nav_state"]==14))
    check("auto_land_observed",any(status["nav_state"]==18))
    check("landed_and_disarmed",bool(landed["landed"][-1] and status["arming_state"][-1]==1 and capture["cleanup_disarm_confirmed"] and not capture["controller_armed_at_return"]))
    check("hil_disabled",not any(status["hil_state"]))
    gps_used=any(any(flags[k]) for k in ("cs_gnss_pos","cs_gnss_vel","cs_gps_hgt","cs_gnss_yaw"))
    check("gps_disabled_and_unfused",log.initial_parameters.get("EKF2_GPS_CTRL")==0 and not gps_used)
    check("no_ulog_dropouts",not log.dropouts)
    arm_commands=[r for r in timeline if r["kind"]=="command_api_completed" and r["command"]==400 and r["params"][0]==1]
    mode_acks=[r for r in timeline if r["kind"]=="command_ack_received" and r["command"]==176 and r["result"]==0]
    arm_acks=[r for r in timeline if r["kind"]=="command_ack_received" and r["command"]==400 and r["result"]==0]
    land_commands=[r for r in timeline if r["kind"]=="command_api_completed" and r["command"]==21]
    land_acks=[r for r in timeline if r["kind"]=="command_ack_received" and r["command"]==21 and r["result"]==0]
    check("startup_arm_and_mode_accepted",bool(arm_commands and mode_acks and arm_acks))
    check("independent_reset_stream_qualified_before_arm",bool(ready_events and arm_commands and ready_events[0]["observed_host_ns"]<arm_commands[0]["started_host_ns"]))
    arm_baselines=[r for r in timeline if r["kind"]=="reset_stream_checked_at_arm"]
    check("fresh_matching_reset_stream_at_arm",bool(arm_baselines) and all(r["native_reset"]==r["mavlink_reset"] and 0<=r["odometry_age_ns"]<=protocol["independent_reset_stream_freshness_wall_ms"]*1e6 for r in arm_baselines))
    check("landing_command_accepted",bool(land_commands and land_acks))
    close_events=[r for r in timeline if r["kind"]=="study_window_closed"]
    check("study_closed_by_lifecycle",bool(close_events and close_events[-1].get("reason")=="controller lifecycle returned; disarm status preserved"))
    activation=next((r["observed_host_ns"] for r in timeline if r["kind"]=="study_activated"),None)
    close=close_events[-1]["observed_host_ns"] if close_events else None
    active=[r for r in telemetry if activation is not None and close is not None and activation<=r["processed_host_ns"]<=close and not r["suppressed"]]
    latencies=[r["processed_host_ns"]-parse_line(r["record"])[1][0] for r in active]
    reset_receipts=[r["received_host_ns"] for r in timeline if r["kind"]=="mavlink_odometry_delivered" and activation is not None and close is not None and activation<=r["received_host_ns"]<=close]
    reset_gap_ms=max((b-a for a,b in zip([activation,*reset_receipts],[*reset_receipts,close],strict=True)),default=math.inf)/1e6 if activation is not None and close is not None else None
    check("independent_reset_stream_fresh_through_mission",bool(reset_receipts) and reset_gap_ms<=protocol["independent_reset_stream_silence_wall_ms"])
    active_event=next((r for r in timeline if r["kind"]=="study_activated"),None)
    imu=None
    if active_event and close_events:
        imu=audit_imu(log,run,args.output,active_event["simulation_ms"]*1000,close_events[-1]["simulation_ms"]*1000)
    check("raw_and_integrated_imu_valid_through_study",imu is not None and imu["original_raw_and_integrated_checks_passed"])
    phase=events.get("lifecycle_hover",{})
    check("settled_hover_completed_before_landing_or_fault","clean_hold_end_ns" in phase)
    metrics={}
    if "clean_hold_end_ns" in phase and events.get("lidar_origin_ns") is not None:
        start,end=phase["settled_start_ns"],phase["clean_hold_end_ns"]
        origin=interpolate_position(truth,events["lidar_origin_ns"])
        assert origin is not None
        target=tuple(a+b for a,b in zip(origin,ned_delta(phase["target_ned_m"]),strict=True))
        points=[p for t,p in truth if start<=t<=end]
        samples=indices(local,start,end)
        estimates=[]
        for i in samples:
            point=interpolate_position(truth,int(local["timestamp_sample"][i])*1000)
            if point is not None:
                reference=ned_delta(tuple(p-o for p,o in zip(point,origin,strict=True)))
                estimates.append(math.dist(reference,tuple(float(local[k][i]) for k in "xyz")))
        fix_errors=lidar_fix_errors(visual,truth,origin,start,end) if visual is not None else []
        ev_samples=indices(flags,start,end)
        fix_times=[int(visual["timestamp"][i])*1000 for i in indices(visual,start,end)] if visual is not None else []
        gap=max((b-a for a,b in zip([start,*fix_times],[*fix_times,end],strict=True)),default=0)/1e9
        metrics=dict(window_start_ns=start,window_end_ns=end,duration_sim_s=(end-start)/1e9,
            actual_extra_clearance_m=sampled_airframe_clearance(points,room,obstacles) if points else None,
            maximum_distance_from_target_m=max((math.dist(p,target) for p in points),default=None),
            local_position_samples=len(samples),maximum_px4_3d_error_m=max(estimates,default=None),
            scored_lidar_fixes=len(fix_errors),maximum_lidar_3d_error_m=max(fix_errors,default=None),
            max_pose_receipt_gap_sim_s=gap,nominal_target_world_enu_m=target,
            actual_altitude_min_m=min((p[2] for p in points),default=None),actual_altitude_max_m=max((p[2] for p in points),default=None))
        check("enough_steady_hover_samples",len(points)>=protocol["minimum_required_hover_samples"] and len(samples)>=protocol["minimum_required_hover_samples"])
        check("full_declared_hold",metrics["duration_sim_s"]>=phase["requested_clean_hold_sim_s"])
        check("steady_hover_clearance",bool(points) and metrics["actual_extra_clearance_m"]>=protocol["extra_clearance_minimum_m"])
        check("steady_hover_tracking",bool(points) and metrics["maximum_distance_from_target_m"]<=protocol["path_and_pose_error_limit_m"])
        check("valid_local_position",bool(samples) and all(local["xy_valid"][i] and local["z_valid"][i] for i in samples))
        check("px4_pose_error",len(estimates)==len(samples)>0 and max(estimates)<=protocol["path_and_pose_error_limit_m"])
        check("lidar_pose_error",bool(fix_errors) and len(fix_errors)==len(fix_times) and max(fix_errors)<=protocol["path_and_pose_error_limit_m"])
        check("external_position_fused_throughout_hover",bool(ev_samples) and all(flags["cs_ev_pos"][i] for i in ev_samples))
    mode_timing={}
    landing_path={}
    if land_commands:
        command=land_commands[0]
        ack=next((r for r in land_acks if r["received_host_ns"]>=command["started_host_ns"]),None)
        if ack:
            mode_timing["land_api_to_ack_wall_ms"]=(ack["received_host_ns"]-command["completed_host_ns"])/1e6
            check("landing_ack_within_limit",0<=mode_timing["land_api_to_ack_wall_ms"]<protocol["land_api_to_accepted_ack_limit_wall_ms"])
        commands=log.get_dataset("vehicle_command").data
        native_land=[int(t) for t,c in zip(commands["timestamp"],commands["command"]) if c==21]
        if native_land:
            command_us=native_land[0]
            land_us=next((int(t) for t,n in zip(status["timestamp"],status["nav_state"]) if int(t)>=command_us and n==18),None)
            mode_timing.update(native_land_command_us=command_us,native_auto_land_us=land_us,
                command_to_auto_land_sim_s=(land_us-command_us)/1e6 if land_us is not None else None)
            check("native_auto_land_transition_within_limit",land_us is not None and 0<=mode_timing["command_to_auto_land_sim_s"]<=protocol["land_command_to_auto_land_limit_sim_s"])
            before=[int(n) for t,n in zip(status["timestamp"],status["nav_state"]) if int(t)<=command_us]
            check("offboard_precedes_landing_command",bool(before) and before[-1]==14)
            descending=[p for t,p in truth if t>=command_us*1000]
            if descending and metrics:
                target=metrics["nominal_target_world_enu_m"]
                side=min(min(p[0],room[0]-p[0],p[1],room[1]-p[1],room[2]-p[2]) for p in descending)
                interior=min((obstacle_distance(p,box) for p in descending for box in obstacles),default=math.inf)
                landing_path=dict(maximum_horizontal_target_error_m=max(math.dist(p[:2],target[:2]) for p in descending),
                    minimum_side_ceiling_obstacle_extra_clearance_m=min(side,interior)-AIRFRAME_RADIUS_M,
                    minimum_model_origin_altitude_m=min(p[2] for p in descending),final_model_origin_enu_m=descending[-1],
                    floor_approach_excluded_from_steady_hover_clearance=True)
        armed_times=[int(t) for t,a in zip(status["timestamp"],status["arming_state"]) if a==2]
        disarm=next((r for r in timeline if r["kind"]=="vehicle_heartbeat" and not r["armed"] and r["received_host_ns"]>command["completed_host_ns"]),None)
        if disarm and armed_times:
            mode_timing["landing_to_disarm_wall_s"]=(disarm["received_host_ns"]-command["completed_host_ns"])/1e9
            check("landing_to_disarm_within_limit",0<=mode_timing["landing_to_disarm_wall_s"]<protocol["landing_to_disarm_limit_wall_s"])
    if capture["case"]=="clean":
        check("clean_supervisor_stays_open",supervisor["state"]=="OPEN" and not supervisor["faults"] and transport["stop_request"] is None)
        check("clean_controller_return",capture["controller_error"] is None)
    else:
        first=supervisor["first_fault"]
        allowed=protocol.get("expected_diagnostic_silence_first_faults",("input_silence","voter_silence"))
        check("declared_silence_is_first_fault",declared_feed_silence(first,supervisor["suppression"],phase,allowed))
        suppressed_kinds={parse_line(r["record"])[0] for r in telemetry if r["suppressed"]}
        check("both_declared_diagnostic_streams_suppressed",suppressed_kinds=={"P","V"})
        check("both_silence_watchdogs_recorded",{"input_silence","voter_silence"}.issubset(supervisor["faults"]))
        check("fault_latched_through_cleanup",supervisor["state"]==transport["qualification"]=="LATCHED")
        check("one_supervisor_stop",len(supervisor["stop_actions"])==transport["messages_sent"].get("supervisor_land",0)==1)
        check("dispatch_within_limit",0<=transport.get("detection_to_land_api_ms",math.inf)<protocol["fault_detection_to_land_api_limit_wall_ms"])
        check("no_setpoint_after_inhibition",transport["stop_request"] is not None and transport["last_mission_send_host_ns"]<=transport["stop_request"]["enqueued_host_ns"])
        check("single_landing_command_after_fault",len(land_commands)==1)
    result=dict(case=capture["case"],qualification_passed=all(checks.values()),checks=checks,
        failed_checks=[k for k,v in checks.items() if not v],controller_error=capture.get("controller_error"),
        first_fault=supervisor["first_fault"],native_reset=supervisor["last_native_reset"],mavlink_reset=supervisor["last_mavlink_reset"],
        maximum_independent_reset_receipt_gap_wall_ms=reset_gap_ms,
        imu_audit=imu,
        steady_hover=metrics,mode_timing=mode_timing,active_native_to_supervisor=stats(latencies) if latencies else None,
        landing_path=landing_path,all_supervisor_fault_reasons=list(supervisor["faults"]),
        captured_legacy_controller_error_expected=capture.get("controller_error_expected"),
        response_validator_scope="P or V diagnostic silence within the recorded suppression window; unrelated or prior faults remain failures",
        supervisor_state=supervisor["state"],audit_writer=audit,recorded_pose_samples=len(truth),
        moving_segment_clearance_qualified=False,coverage_flight=False,candidate_promoted=False,
        limitations="Controlled stationary hover and landing only; climb/ground-contact phases are outside the scored steady-hover clearance window. No moving-segment clearance or coverage repeatability claim.")
    (args.output/"qualification.json").write_text(json.dumps(result,indent=2)+"\n")
    # The prerequisite is kept beside the actual capture; do not overwrite a prior score.
    if not args.no_capture_qualification and not (run/"qualification.json").exists():
        (run/"qualification.json").write_text(json.dumps(result,indent=2)+"\n")
    print(json.dumps(result,indent=2),flush=True)


if __name__=="__main__": main()
