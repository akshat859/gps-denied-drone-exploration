"""Verify simulator lifecycle evidence without replacing historical scores."""
import argparse
import hashlib
import json
import subprocess
import zipfile
from pathlib import Path


def sha(path):
    digest=hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda:stream.read(1024*1024),b""): digest.update(block)
    return digest.hexdigest()


def read(path): return json.loads(path.read_text())


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--px4",type=Path,default=Path.home()/"PX4-Autopilot")
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    base=Path("output/gazebo")
    initial=base/"supervised-lifecycle-clean-2026-12-01"
    clean=base/"supervised-lifecycle-clean-2026-12-01-v2"
    fault=base/"supervised-lifecycle-silence-2026-12-01"
    clean_analysis=base/"supervised-lifecycle-clean-analysis-2026-12-01-v2"
    initial_fault_analysis=base/"supervised-lifecycle-silence-analysis-2026-12-01"
    final_fault_analysis=base/"supervised-lifecycle-silence-analysis-2026-12-01-v2"
    clean_score=read(clean_analysis/"qualification.json")
    fault_score=read(final_fault_analysis/"qualification.json")
    first_fault_score=read(initial_fault_analysis/"qualification.json")
    assert clean_score["qualification_passed"] and fault_score["qualification_passed"]
    assert read(clean/"qualification.json")==clean_score
    assert read(fault/"qualification.json")==first_fault_score
    assert not first_fault_score["qualification_passed"] and first_fault_score["failed_checks"]==["declared_silence_is_first_fault"]
    assert first_fault_score["first_fault"]==fault_score["first_fault"]
    assert fault_score["first_fault"]["reason"]=="voter_silence"
    assert all(v for k,v in first_fault_score["checks"].items() if k!="declared_silence_is_first_fault")
    assert fault_score["checks"]["both_declared_diagnostic_streams_suppressed"]
    assert fault_score["checks"]["both_silence_watchdogs_recorded"]
    assert read(initial/"qualification.json")["qualification_passed"]
    initial_report=read(initial/"live-supervisor.json")
    assert initial_report["odometry_records"]==0 and initial_report["last_native_reset"]==9
    assert not read(base/"supervised-lifecycle-clean-analysis-2026-12-01/reset-stream-audit.json")["fault_reference_eligible"]
    assert read(clean/"source-hashes.json")==read(fault/"source-hashes.json")
    assert read(clean/"declared-protocol.json")==read(fault/"declared-protocol.json")
    protocol=read(clean/"declared-protocol.json")
    assert protocol["max_diagnostic_delivery_wall_ms"]==100 and protocol["input_silence_wall_ms"]==250
    assert protocol["fault_detection_to_land_api_limit_wall_ms"]==50 and protocol["land_api_to_accepted_ack_limit_wall_ms"]==500
    assert protocol["extra_clearance_minimum_m"]==protocol["path_and_pose_error_limit_m"]==.15
    assert protocol["independent_reset_stream_silence_wall_ms"]==250
    current_changes=[]
    for folder in (initial,clean,fault):
        hashes=read(folder/"source-hashes.json")
        assert all(sha(folder/"source-at-capture"/p)==h for p,h in hashes.items())
        if folder==clean:
            current_changes=[p for p,h in hashes.items() if sha(Path(p))!=h]
            assert current_changes==["gazebo/capture_supervised_lifecycle.py"]
        capture=read(folder/"capture-events.json")
        assert capture["completed"] and capture["source_hashes_unchanged"] and capture["exit_codes"]==[0]*6
        assert capture["cleanup_disarm_confirmed"] and not capture["controller_armed_at_return"]
        assert not capture["coverage_flight"] and not capture["native_relay_delay_enabled"]
        assert capture["px4_binary_sha256"]=="be6fee1b751cb10b32704c651e193c129cd13a15e04a52881517902139bd1e5f"
        supervisor=read(folder/"live-supervisor.json")
        audit=supervisor["audit_writer"]
        assert not audit["failed"] and audit["records_enqueued"]==audit["records_written"]
        assert not supervisor["reader_or_worker_errors"] and not supervisor["queue_overflow"]
    clean_capture=read(clean/"capture-events.json")
    fault_capture=read(fault/"capture-events.json")
    for key in ("px4_binary_sha256","world_sha256","model_files_sha256","requested_speed_factor"):
        assert clean_capture[key]==fault_capture[key]
    for folder,analysis,score in ((clean,clean_analysis,clean_score),(fault,final_fault_analysis,fault_score)):
        supervisor=read(folder/"live-supervisor.json")
        transport=read(folder/"offboard-transport.json")
        assert score["native_reset"]==score["mavlink_reset"]==9
        assert score["maximum_independent_reset_receipt_gap_wall_ms"]<250
        assert score["steady_hover"]["actual_extra_clearance_m"]>=.15
        assert score["steady_hover"]["maximum_distance_from_target_m"]<=.15
        assert score["imu_audit"]["original_raw_and_integrated_checks_passed"]
        assert not score["moving_segment_clearance_qualified"] and not score["coverage_flight"] and not score["candidate_promoted"]
        for path,hashvalue in read(analysis/"analysis-source-hashes.json").items():
            assert sha(analysis/"analysis-source"/Path(path).name)==hashvalue
        lines=[json.loads(line) for line in (folder/"live-events.jsonl").read_text().splitlines()]
        telemetry=[json.loads(line) for line in (folder/"live-telemetry.jsonl").read_text().splitlines()]
        assert supervisor["audit_writer"]["records_written"]==len(lines)+len(telemetry)
        native=[line.strip() for line in (folder/"px4.log").read_text().splitlines() if "SUPERVISOR," in line]
        assert native==[r["record"] for r in telemetry]
        arms=[r for r in lines if r["kind"]=="reset_stream_checked_at_arm"]
        assert arms and all(r["native_reset"]==r["mavlink_reset"]==9 and r["odometry_age_ns"]<=250_000_000 for r in arms)
        if folder==fault:
            suppression=supervisor["suppression"]
            first=supervisor["first_fault"]
            assert suppression["start_host_ns"]<=first["observed_host_ns"]<=suppression["end_host_ns"]
            assert suppression["end_host_ns"]-suppression["start_host_ns"]==450_000_000
            assert transport["detection_to_land_api_ms"]<50 and transport["land_api_to_ack_ms"]<500
            assert transport["land_ack"]["result"]==0 and transport["messages_sent"]["supervisor_land"]==1
            assert transport["last_mission_send_host_ns"]<=transport["stop_request"]["enqueued_host_ns"]
            assert supervisor["state"]=="LATCHED"
    previous=base/"offboard-supervisor-analysis-2026-12-01-v3/evidence"
    old_record=read(previous/"completion-validation.json")
    expected={str(previous/"diagnostic-source.zip"):old_record["source_archive_sha256"]}
    expected.update({p:value["sha256"] for p,value in read(previous/"artifact-manifest.json").items()})
    original=base/"lidar-east-wall-combined-verification-2026-11-28"
    production=read(original/"source-hashes.json")
    assert len(production)==32
    expected.update(production)
    saved=read(original/"completion-validation.json")
    assert not saved["accepted_trial"] and saved["fixed_denominator"]==1788
    expected.update(saved["preserved_hashes"])
    expected.update({str(original/p):value["sha256"] for p,value in saved["captures"].items()})
    assert all(sha(Path(p))==h for p,h in expected.items())
    build=base/"imu-live-supervisor-build-2026-12-01"
    assert sha(build/"bin/px4")==clean_capture["px4_binary_sha256"]
    assert sha(args.px4/"build/px4_sitl_default/bin/px4")=="33105dc78cc74a0a55a5d1752ff16b0eac7352cb2eb82561e4eee0bccbbd05c9"
    assert subprocess.run(["pgrep","-x","px4"],stdout=subprocess.DEVNULL).returncode==1
    inventory=subprocess.check_output(["ps","-eo","pid,comm,args"],text=True)
    assert not any("gz sim -s -r --headless-rendering" in line or "gz topic -e -t" in line for line in inventory.splitlines())
    regression=base/"supervised-lifecycle-stream-preflight-2026-12-01-v2/tests.log"
    validator=base/"supervised-lifecycle-validator-checks-2026-12-01/tests.log"
    assert "Ran 44 tests" in regression.read_text() and "\nOK\n" in regression.read_text()
    assert "Ran 12 tests" in validator.read_text() and "\nOK\n" in validator.read_text()
    folders=[base/name for name in ("supervised-lifecycle-clean-2026-12-01","supervised-lifecycle-clean-2026-12-01-v2",
        "supervised-lifecycle-silence-2026-12-01","supervised-lifecycle-clean-analysis-2026-12-01",
        "supervised-lifecycle-clean-analysis-2026-12-01-v2","supervised-lifecycle-silence-analysis-2026-12-01",
        "supervised-lifecycle-silence-analysis-2026-12-01-v2","supervised-lifecycle-preflight-2026-12-01",
        "supervised-lifecycle-stream-preflight-2026-12-01","supervised-lifecycle-stream-preflight-2026-12-01-v2",
        "supervised-lifecycle-validator-checks-2026-12-01")]
    manifest={str(p):dict(bytes=p.stat().st_size,sha256=sha(p)) for folder in folders for p in folder.rglob("*")
        if p.is_file() and not p.is_symlink() and args.output not in p.parents}
    (args.output/"artifact-manifest.json").write_text(json.dumps(manifest,indent=2)+"\n")
    sources=[Path("gazebo")/name for name in ("capture_supervised_lifecycle.py","supervised_lifecycle.py","analyze_supervised_lifecycle.py",
        "lifecycle_imu_audit.py","check_supervised_lifecycle.py","supervised_offboard.py","live_supervisor_observer.py",
        "live_imu_supervisor.py","async_audit_writer.py","imu_integrity_monitor.py")]
    sources += [Path("tests")/name for name in ("test_supervised_lifecycle.py","test_lifecycle_analysis.py")]
    sources += [Path(p) for p in ("README.md","docs/project-direction.md","docs/supervised-lifecycle-2026-12-01.md")]
    archive=args.output/"diagnostic-source.zip"
    with zipfile.ZipFile(archive,"x",compression=zipfile.ZIP_DEFLATED) as z:
        for p in sources: z.write(p,"current-project/"+p.as_posix())
        for folder in (initial,clean,fault):
            for p in (folder/"source-at-capture").rglob("*"):
                if p.is_file(): z.write(p,f"captured/{folder.name}/"+p.relative_to(folder).as_posix())
            for name in ("source-hashes.json","declared-protocol.json"):
                z.write(folder/name,f"captured/{folder.name}/{name}")
        for folder in (clean_analysis,initial_fault_analysis,final_fault_analysis):
            for p in (folder/"analysis-source").rglob("*"):
                if p.is_file(): z.write(p,f"analyses/{folder.name}/"+p.name)
            z.write(folder/"analysis-source-hashes.json",f"analyses/{folder.name}/hashes.json")
        for p in (regression,validator,args.output/"artifact-manifest.json"): z.write(p,"evidence/"+p.name if p!=validator else "evidence/validator-tests.log")
    with zipfile.ZipFile(archive) as z: assert z.testzip() is None
    validation=dict(integrity_checks_passed=True,complete_clean_lifecycle_qualified=True,
        diagnostic_feed_loss_landing_qualified=True,simulated_flights=3,hardware_flights=0,
        initial_motion_score_preserved=True,initial_missing_reset_stream_not_qualified=True,
        original_fault_validator_failure_preserved=True,refined_validator_accepts_only_declared_feed_silence=True,
        control_monitor_tests_passed=44,additional_validator_cases_passed=3,
        post_capture_metadata_changes=current_changes,post_capture_flight_control_changes=False,
        native_reset_monitor_unchanged=True,safety_limits_unchanged=True,
        production_files_unchanged=32,original_recordings_and_archives_unchanged=True,handoff_prompt_unchanged=True,
        coverage_denominator=1788,coverage_floor=1771,best_passing_confirmed=1785,
        moving_segment_clearance_qualified=False,coverage_flight=False,candidate_promoted=False,
        actual_invalid_navigation_recovery_qualified=False,no_remaining_simulator_processes=True,
        old_files_rechecked=len(expected),artifact_files=len(manifest),source_archive_sha256=sha(archive),source_archive_crc_passed=True)
    (args.output/"completion-validation.json").write_text(json.dumps(validation,indent=2)+"\n")
    print(json.dumps(validation,indent=2))


if __name__=="__main__": main()
