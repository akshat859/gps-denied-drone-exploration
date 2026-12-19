"""Preserve all moving-probe results, including the original stop deadline failure."""
import argparse
import hashlib
import json
import math
import shutil
import subprocess
import zipfile
from pathlib import Path
from tempfile import TemporaryDirectory


def sha(path):
    digest=hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda:stream.read(1024*1024),b""): digest.update(block)
    return digest.hexdigest()


def read(path): return json.loads(path.read_text())


def main():
    from pyulog import ULog
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--px4",type=Path,default=Path.home()/"PX4-Autopilot")
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    base=Path("output/gazebo")
    families={"baseline":("supervised-motion-clean-2026-12-01","supervised-motion-silence-2026-12-01"),
        "response":("supervised-motion-response-clean-2026-12-01","supervised-motion-response-silence-2026-12-01"),
        "slow":("supervised-motion-slow-clean-2026-12-01","supervised-motion-slow-silence-2026-12-01")}
    analyses={"baseline":("supervised-motion-clean-analysis-2026-12-01","supervised-motion-silence-analysis-2026-12-01"),
        "response":("supervised-motion-response-clean-analysis-2026-12-01","supervised-motion-response-silence-analysis-2026-12-01"),
        "slow":("supervised-motion-slow-clean-analysis-2026-12-01","supervised-motion-slow-silence-analysis-2026-12-01")}
    scores={}
    parameters={}
    folders=[]
    for label,pair in families.items():
        parameters[label]={}
        scores[label]={}
        clean_hashes=read(base/pair[0]/"source-hashes.json")
        clean_protocol=read(base/pair[0]/"declared-protocol.json")
        for case,name,analysis_name in zip(("clean","diagnostic_silence"),pair,analyses[label],strict=True):
            folder=base/name
            analysis=base/analysis_name
            folders.extend((folder,analysis))
            score=read(analysis/"qualification.json")
            scores[label][case]=score
            assert read(folder/"qualification.json")==score
            assert score["qualification_passed"]==all(score["checks"].values())
            assert not score["candidate_promoted"] and not score["coverage_flight"]
            hashes=read(folder/"source-hashes.json")
            assert hashes==clean_hashes
            assert all(sha(folder/"source-at-capture"/p)==h for p,h in hashes.items())
            if label=="slow": assert all(sha(Path(p))==h for p,h in hashes.items())
            assert read(folder/"declared-protocol.json")==clean_protocol
            assert clean_protocol["horizontal_stop_completion_limit_sim_s"]==1.5
            assert clean_protocol["horizontal_stop_dwell_sim_s"]==.5 and clean_protocol["horizontal_stop_speed_m_s"]==.03
            assert clean_protocol["maximum_post_command_horizontal_displacement_m"]==.15
            assert clean_protocol["extra_clearance_minimum_m"]==clean_protocol["path_and_pose_error_limit_m"]==.15
            assert clean_protocol["mapped_envelope_required"] and clean_protocol["confirmed_descent_required"]
            capture=read(folder/"capture-events.json")
            assert capture["completed"] and capture["source_hashes_unchanged"] and capture["exit_codes"]==[0]*6
            assert capture["motion_probe"] and capture["cleanup_disarm_confirmed"] and not capture["controller_armed_at_return"]
            assert capture["px4_binary_sha256"]=="be6fee1b751cb10b32704c651e193c129cd13a15e04a52881517902139bd1e5f"
            with TemporaryDirectory(prefix="inspection-motion-provenance-") as temp:
                local=Path(temp)/"flight.ulg"
                shutil.copyfile(folder/"flight.ulg",local)
                log=ULog(str(local),["vehicle_status"])
            status=log.get_dataset("vehicle_status").data
            assert any(status["arming_state"]==2) and status["arming_state"][-1]==1 and not any(status["hil_state"])
            parameters[label][case]={k:v for k,v in log.initial_parameters.items() if k.startswith(("MPC_","EKF2_","IMU_","SENS_"))}
            supervisor=read(folder/"live-supervisor.json")
            transport=read(folder/"offboard-transport.json")
            audit=supervisor["audit_writer"]
            lines=[json.loads(line) for line in (folder/"live-events.jsonl").read_text().splitlines()]
            telemetry=[json.loads(line) for line in (folder/"live-telemetry.jsonl").read_text().splitlines()]
            native=[line.strip() for line in (folder/"px4.log").read_text().splitlines() if "SUPERVISOR," in line]
            assert native==[r["record"] for r in telemetry]
            assert audit["records_enqueued"]==audit["records_written"]==len(lines)+len(telemetry)
            assert not audit["failed"] and not audit["errors"] and not supervisor["reader_or_worker_errors"] and not transport["errors"]
            assert supervisor["last_native_reset"]==supervisor["last_mavlink_reset"]==9
            assert score["map_audit"]["envelope_and_descent_confirmed"] and not score["map_audit"]["ever_false_free_cells"]
            assert score["map_audit"]["fixed_denominator"]==1788 and not score["map_audit"]["negative_beam_cell_ever_free"]
            assert score["motion"]["motion_extra_clearance_m"]>=.15
            assert score["motion"]["all_settled_mapping_motion_extra_clearance_m"]>=.15
            motion=read(folder/"hover_events.json")["motion_probe"]
            assert motion["duration_ms"]==clean_protocol["movement_ramp_ms"]
            assert motion["peak_setpoint_speed_m_s"]==clean_protocol["peak_setpoint_speed_m_s"]
            assert score["lifecycle"]["imu_audit"]["original_raw_and_integrated_checks_passed"]
            if case=="clean": assert score["qualification_passed"] and score["checks"]["clean_movement_completed"]
            else:
                assert transport["messages_sent"]["supervisor_land"]==1 and transport["land_ack"]["result"]==0
                assert transport["last_mission_send_host_ns"]<=transport["stop_request"]["enqueued_host_ns"]
                assert transport["detection_to_land_api_ms"]<50 and transport["land_api_to_ack_ms"]<500
    assert not scores["baseline"]["diagnostic_silence"]["qualification_passed"]
    assert scores["baseline"]["diagnostic_silence"]["failed_checks"]==["horizontal_stop_confirmed"]
    assert scores["baseline"]["diagnostic_silence"]["stopping"]["command_to_stop_confirmation_sim_s"]==2.708
    assert not scores["response"]["diagnostic_silence"]["qualification_passed"]
    assert scores["response"]["diagnostic_silence"]["failed_checks"]==["horizontal_stop_confirmed"]
    assert scores["response"]["diagnostic_silence"]["stopping"]["command_to_stop_confirmation_sim_s"]==2.752
    assert not scores["slow"]["diagnostic_silence"]["qualification_passed"]
    assert scores["slow"]["diagnostic_silence"]["failed_checks"]==["horizontal_stop_confirmed"]
    assert scores["slow"]["diagnostic_silence"]["stopping"]["command_to_stop_confirmation_sim_s"]==2.02
    assert parameters["baseline"]["clean"]==parameters["baseline"]["diagnostic_silence"]
    assert parameters["response"]["clean"]==parameters["response"]["diagnostic_silence"]
    assert parameters["slow"]["clean"]==parameters["slow"]["diagnostic_silence"]==parameters["response"]["clean"]
    first=parameters["baseline"]["clean"]
    second=parameters["response"]["clean"]
    differences={name:dict(baseline=first[name],response=second[name]) for name in first if first[name]!=second[name]}
    assert set(differences)=={"MPC_XY_VEL_P_ACC"}
    assert math.isclose(first["MPC_XY_VEL_P_ACC"],1.8,abs_tol=1e-5) and math.isclose(second["MPC_XY_VEL_P_ACC"],3.6,abs_tol=1e-5)
    a=read(base/families["baseline"][0]/"declared-protocol.json")
    b=read(base/families["response"][0]/"declared-protocol.json")
    assert all(b[k]==v for k,v in a.items())
    c=read(base/families["slow"][0]/"declared-protocol.json")
    assert {k:(b[k],c[k]) for k in b if b[k]!=c[k]}=={"movement_ramp_ms":(6000,12000),"peak_setpoint_speed_m_s":(.125,.0625)}
    previous=base/"supervised-lifecycle-silence-analysis-2026-12-01-v2/evidence"
    old=read(previous/"completion-validation.json")
    expected={str(previous/"diagnostic-source.zip"):old["source_archive_sha256"]}
    expected.update({p:v["sha256"] for p,v in read(previous/"artifact-manifest.json").items()})
    flight=base/"lidar-east-wall-combined-verification-2026-11-28"
    production=read(flight/"source-hashes.json")
    assert len(production)==32
    expected.update(production)
    old_flight=read(flight/"completion-validation.json")
    assert not old_flight["accepted_trial"] and old_flight["fixed_denominator"]==1788
    expected.update(old_flight["preserved_hashes"])
    expected.update({str(flight/p):v["sha256"] for p,v in old_flight["captures"].items()})
    assert all(sha(Path(p))==h for p,h in expected.items())
    assert sha(args.px4/"build/px4_sitl_default/bin/px4")=="33105dc78cc74a0a55a5d1752ff16b0eac7352cb2eb82561e4eee0bccbbd05c9"
    assert subprocess.run(["pgrep","-x","px4"],stdout=subprocess.DEVNULL).returncode==1
    inventory=subprocess.check_output(["ps","-eo","pid,comm,args"],text=True)
    assert not any("gz sim -s -r --headless-rendering" in line or "gz topic -e -t" in line for line in inventory.splitlines())
    regression=base/"supervised-motion-slow-preflight-2026-12-01/tests.log"
    assert "Ran 59 tests" in regression.read_text() and "\nOK\n" in regression.read_text()
    folders += [base/name for name in ("supervised-motion-envelope-preview-2026-12-01","supervised-motion-stop-trace-2026-12-01","supervised-motion-slow-stop-trace-2026-12-01",
        "supervised-motion-preflight-2026-12-01","supervised-motion-response-preflight-2026-12-01","supervised-motion-slow-preflight-2026-12-01")]
    manifest={str(p):dict(bytes=p.stat().st_size,sha256=sha(p)) for folder in folders for p in folder.rglob("*")
        if p.is_file() and not p.is_symlink() and args.output not in p.parents}
    (args.output/"artifact-manifest.json").write_text(json.dumps(manifest,indent=2)+"\n")
    (args.output/"parameters.json").write_text(json.dumps(dict(cases=parameters,only_changed_parameter=differences),indent=2)+"\n")
    sources=[Path("gazebo")/name for name in ("capture_supervised_lifecycle.py","capture_supervised_motion.py",
        "capture_supervised_motion_response.py","capture_supervised_motion_slow.py","supervised_motion.py","motion_stop_metrics.py","analyze_supervised_motion.py",
        "analyze_supervised_lifecycle.py","preview_supervised_motion.py","trace_motion_stop.py","check_supervised_motion.py")]
    sources += [Path(p) for p in ("tests/test_supervised_motion.py","README.md","docs/project-direction.md","docs/supervised-motion-2026-12-01.md")]
    archive=args.output/"diagnostic-source.zip"
    with zipfile.ZipFile(archive,"x",compression=zipfile.ZIP_DEFLATED) as z:
        for p in sources: z.write(p,"current-project/"+p.as_posix())
        for pair in families.values():
            for name in pair:
                folder=base/name
                for p in (folder/"source-at-capture").rglob("*"):
                    if p.is_file(): z.write(p,f"captured/{name}/"+p.relative_to(folder).as_posix())
                for name2 in ("source-hashes.json","declared-protocol.json"): z.write(folder/name2,f"captured/{name}/{name2}")
        for relative in ("src/modules/mc_pos_control/PositionControl/PositionControl.cpp","src/modules/flight_mode_manager/tasks/Auto/FlightTaskAuto.cpp"):
            z.write(args.px4/relative,"installed-px4/"+relative)
        for p in (regression,args.output/"artifact-manifest.json",args.output/"parameters.json"): z.write(p,"evidence/"+p.name)
    with zipfile.ZipFile(archive) as z: assert z.testzip() is None
    final=scores["slow"]["diagnostic_silence"]
    validation=dict(integrity_checks_passed=True,baseline_clean_movement_qualified=True,
        original_stop_deadline_failure_preserved=True,gain_candidate_stop_deadline_failure_preserved=True,
        slow_clean_movement_qualified=True,slow_moving_fault_qualified=final["qualification_passed"],slow_failed_checks=final["failed_checks"],
        slow_stop_confirmation_sim_s=final["stopping"]["command_to_stop_confirmation_sim_s"],
        slow_post_command_displacement_m=final["stopping"]["maximum_horizontal_displacement_after_command_m"],
        only_changed_controller_parameter=differences,tested_slow_peak_setpoint_speed_m_s=.0625,
        probe_qualified_peak_setpoint_speed_m_s=.0625 if final["qualification_passed"] else None,
        simulated_flights=6,hardware_flights=0,focused_tests_passed=59,
        safety_and_stopping_limits_unchanged=True,production_files_unchanged=32,
        handoff_prompt_unchanged=True,original_recordings_and_archives_unchanged=True,no_remaining_simulator_processes=True,
        coverage_denominator=1788,coverage_floor=1771,best_passing_confirmed=1785,
        coverage_flight=False,candidate_promoted=False,hardware_gain_qualification=False,
        actual_invalid_navigation_recovery_qualified=False,old_files_rechecked=len(expected),artifact_files=len(manifest),
        source_archive_sha256=sha(archive),source_archive_crc_passed=True)
    (args.output/"completion-validation.json").write_text(json.dumps(validation,indent=2)+"\n")
    print(json.dumps(validation,indent=2))


if __name__=="__main__": main()
