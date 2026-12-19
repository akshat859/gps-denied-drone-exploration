"""Score map authorization, motion clearance and stopping separately from landing."""
import argparse
import hashlib
import json
import math
import shutil
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from drone_inspection.clearance import read_trajectory
from drone_inspection.multilevel import read_room,free_voxels
from drone_inspection.planned_leg import sampled_airframe_clearance,point_segment_distance,landing_column_clear
from drone_inspection.vertical_trial import clearance_bound
from drone_inspection.gps_denied_hover import indices,interpolate_position,lidar_fix_errors,leg_setpoint
from drone_inspection.sitl_route import ned_delta
from drone_inspection.registered_handoff import leg_envelope_confirmed
from gazebo.motion_stop_metrics import stopping


def read(path): return json.loads(path.read_text())


def main():
    from pyulog import ULog
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run",type=Path)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    output=args.output
    run=args.run
    component=subprocess.run([sys.executable,"-m","gazebo.analyze_supervised_lifecycle",str(run),
        "--output",str(output/"lifecycle"),"--no-capture-qualification"],capture_output=True,text=True)
    (output/"lifecycle-analysis.log").write_text(component.stdout+component.stderr)
    if component.returncode: raise RuntimeError("lifecycle component analysis failed; saved log retained")
    lifecycle=read(output/"lifecycle/qualification.json")
    protocol=read(run/"declared-protocol.json")
    capture=read(run/"capture-events.json")
    events=read(run/"hover_events.json")
    motion=events.get("motion_probe",{})
    check_values=dict(lifecycle["checks"])
    def check(name,value): check_values[name]=bool(value)
    check("motion_phase_reached",bool(motion))
    metrics={}
    stop_metrics=None
    map_audit={}
    control_parameters={}
    if motion:
        with TemporaryDirectory(prefix="inspection-motion-analysis-") as temp:
            local_file=Path(temp)/"flight.ulg"
            shutil.copyfile(run/"flight.ulg",local_file)
            log=ULog(str(local_file),["vehicle_local_position","vehicle_visual_odometry","estimator_status_flags"])
        local=log.get_dataset("vehicle_local_position").data
        visual=log.get_dataset("vehicle_visual_odometry").data
        flags=log.get_dataset("estimator_status_flags").data
        control_parameters={k:v for k,v in log.initial_parameters.items() if k.startswith("MPC_")}
        check("declared_controller_parameters_applied",all(math.isclose(log.initial_parameters.get(k,math.nan),v,abs_tol=1e-5) for k,v in capture.get("parameter_overrides",{}).items()))
        truth=read_trajectory(run/"poses.jsonl",complete_lines_only=True)
        room,obstacles=read_room(Path("gazebo/worlds/partitioned_inspection.sdf"))
        reference=free_voxels(room,obstacles)
        snapshot=read(run/"handoff_map-01.json")
        free=set(map(tuple,snapshot["free"]))
        ever=set(map(tuple,snapshot["ever_free"]))
        proposed=(motion["start_map_enu_m"],motion["end_map_enu_m"])
        map_audit=dict(mapping_scans=snapshot["scans"],confirmed_free_cells=len(free),fixed_denominator=len(reference),
            false_free_cells=sorted(free-reference),ever_false_free_cells=sorted(ever-reference),
            negative_beam_cell_ever_free=(3,10,4) in ever,
            envelope_and_descent_confirmed=leg_envelope_confirmed(proposed,free),
            offline_proposed_extra_clearance_m=clearance_bound(proposed,room,obstacles),
            offline_descent_clear=landing_column_clear(proposed,obstacles),
            map_sha256=hashlib.sha256((run/"handoff_map-01.json").read_bytes()).hexdigest(),
            last_map_scan_ns=snapshot["last_scan_ns"],map_handoff_ns=motion["map_handoff_ns"])
        check("same_flight_map_authorized_motion",map_audit["envelope_and_descent_confirmed"] and map_audit["map_sha256"]==motion["map_sha256"])
        check("map_uses_only_pre_handoff_evidence",map_audit["last_map_scan_ns"]<=map_audit["map_handoff_ns"]<motion["start_ns"])
        check("zero_ever_false_free",not map_audit["false_free_cells"] and not map_audit["ever_false_free_cells"] and not map_audit["negative_beam_cell_ever_free"])
        check("proposed_geometry_and_descent_pass",map_audit["offline_proposed_extra_clearance_m"]>=.15 and map_audit["offline_descent_clear"])
        check("fixed_reference_denominator",len(reference)==1788)
        origin=interpolate_position(truth,events["lidar_origin_ns"])
        assert origin is not None
        start=motion["start_ns"]
        land_ns=lifecycle["mode_timing"]["native_land_command_us"]*1000
        finish=motion.get("ramp_completed_ns",min(motion["end_ns"],land_ns))
        observed=[p for t,p in truth if start<=t<=finish]
        all_prefloor=[p for t,p in truth if events["lifecycle_hover"]["settled_start_ns"]<=t<=land_ns]
        errors=[]
        temporal=[]
        distances=[]
        for t,p in truth:
            if start<=t<=finish:
                local_ned=ned_delta(tuple(a-b for a,b in zip(p,origin,strict=True)))
                distances.append(point_segment_distance(local_ned,motion["start_ned_m"],motion["end_ned_m"]))
                command=leg_setpoint(motion["start_ned_m"],motion["offset_ned_m"],(t-start)/1e6,motion["duration_ms"])
                temporal.append(math.dist(local_ned,command))
        samples=indices(local,start,finish)
        for i in samples:
            p=interpolate_position(truth,int(local["timestamp_sample"][i])*1000)
            if p is not None:
                expected=ned_delta(tuple(a-b for a,b in zip(p,origin,strict=True)))
                errors.append(math.dist(expected,tuple(float(local[k][i]) for k in "xyz")))
        fixes=lidar_fix_errors(visual,truth,origin,start,finish)
        fix_times=[int(visual["timestamp"][i])*1000 for i in indices(visual,start,finish)]
        ev=indices(flags,start,finish)
        metrics=dict(start_ns=start,motion_score_end_ns=finish,duration_sim_s=(finish-start)/1e9,
            motion_extra_clearance_m=sampled_airframe_clearance(observed,room,obstacles) if observed else None,
            all_settled_mapping_motion_extra_clearance_m=sampled_airframe_clearance(all_prefloor,room,obstacles) if all_prefloor else None,
            maximum_distance_to_segment_m=max(distances,default=None),maximum_temporal_setpoint_error_m=max(temporal,default=None),
            maximum_px4_pose_error_m=max(errors,default=None),maximum_lidar_pose_error_m=max(fixes,default=None),
            scored_local_samples=len(samples),scored_lidar_fixes=len(fixes))
        check("moving_clearance",bool(observed) and metrics["motion_extra_clearance_m"]>=protocol["extra_clearance_minimum_m"])
        check("mapping_hold_and_motion_clearance",bool(all_prefloor) and metrics["all_settled_mapping_motion_extra_clearance_m"]>=protocol["extra_clearance_minimum_m"])
        check("moving_path_error",bool(distances) and max(distances)<=protocol["path_and_pose_error_limit_m"])
        check("moving_temporal_tracking_error",bool(temporal) and max(temporal)<=protocol["path_and_pose_error_limit_m"])
        check("moving_local_position_valid",bool(samples) and all(local["xy_valid"][i] and local["z_valid"][i] for i in samples))
        check("moving_px4_pose_error",len(errors)==len(samples)>0 and max(errors)<=protocol["path_and_pose_error_limit_m"])
        check("moving_lidar_pose_error",len(fixes)==len(fix_times)>0 and max(fixes)<=protocol["path_and_pose_error_limit_m"])
        check("moving_external_position_fused",bool(ev) and all(flags["cs_ev_pos"][i] for i in ev))
        end_point=interpolate_position(truth,motion.get("post_hold_end_ns",finish))
        start_point=interpolate_position(truth,start)
        if start_point and end_point:
            metrics["actual_horizontal_displacement_m"]=math.dist(start_point[:2],end_point[:2])
            endpoint_ned=ned_delta(tuple(a-b for a,b in zip(end_point,origin,strict=True)))
            metrics["endpoint_error_m"]=math.dist(endpoint_ned,motion["end_ned_m"])
        if capture["case"]=="clean":
            check("clean_movement_completed",motion["outcome"]=="completed" and "post_hold_end_ns" in motion)
            check("clean_motion_distance",metrics.get("actual_horizontal_displacement_m",0)>=protocol["minimum_clean_displacement_m"])
            check("clean_endpoint_error",metrics.get("endpoint_error_m",math.inf)<=protocol["path_and_pose_error_limit_m"])
        else:
            stop_metrics=stopping(truth,land_ns,speed_limit=protocol["horizontal_stop_speed_m_s"],dwell_s=protocol["horizontal_stop_dwell_sim_s"])
            check("fault_injected_during_commanded_movement","injection_ns" in motion and start<motion["injection_ns"]<land_ns and .5<=motion["injection_command_progress"]<1)
            check("moving_at_land_command",stop_metrics is not None and stop_metrics["precommand_horizontal_speed_m_s"] is not None and stop_metrics["precommand_horizontal_speed_m_s"]>=protocol["minimum_speed_at_land_command_m_s"])
            check("horizontal_stop_confirmed",stop_metrics is not None and stop_metrics["command_to_stop_confirmation_sim_s"] is not None and stop_metrics["command_to_stop_confirmation_sim_s"]<=protocol["horizontal_stop_completion_limit_sim_s"])
            check("post_command_horizontal_displacement_bounded",stop_metrics is not None and stop_metrics["maximum_horizontal_displacement_after_command_m"]<=protocol["maximum_post_command_horizontal_displacement_m"])
            check("truth_pose_sampling_sufficient",stop_metrics is not None and stop_metrics["maximum_truth_pose_gap_sim_s"]<=protocol["maximum_truth_pose_gap_sim_s"])
    result=dict(case=capture["case"],qualification_passed=all(check_values.values()),checks=check_values,
        failed_checks=[k for k,v in check_values.items() if not v],map_audit=map_audit,motion=metrics,stopping=stop_metrics,
        lifecycle=lifecycle,motion_probe=True,moving_segment_clearance_qualified=bool(metrics and check_values.get("moving_clearance") and check_values.get("mapping_hold_and_motion_clearance")),
        controller_parameters=control_parameters,declared_parameter_overrides=capture.get("parameter_overrides",{}),
        coverage_flight=False,candidate_promoted=False,
        limitations="One scripted 0.5 m low-speed segment gated by a same-flight map. Not a coverage mission, reliability batch, invalid-navigation recovery or hardware validation.")
    (output/"qualification.json").write_text(json.dumps(result,indent=2)+"\n")
    if not (run/"qualification.json").exists(): (run/"qualification.json").write_text(json.dumps(result,indent=2)+"\n")
    for source in (Path(__file__),Path("gazebo/motion_stop_metrics.py")):
        target=output/"analysis-source"/source.name
        target.parent.mkdir(exist_ok=True)
        target.write_bytes(source.read_bytes())
    print(json.dumps({k:v for k,v in result.items() if k!="lifecycle"},indent=2),flush=True)


if __name__=="__main__": main()
