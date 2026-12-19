"""Archive all offboard-adapter attempts, keeping qualification and integrity separate."""
import argparse
import hashlib
import inspect
import json
import shutil
import subprocess
import zipfile
from pathlib import Path
from tempfile import TemporaryDirectory

from gazebo.analyze_live_supervisor import stats
from gazebo.live_imu_supervisor import parse_line


def sha(path):
    digest=hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda:stream.read(1024*1024),b""): digest.update(block)
    return digest.hexdigest()


def read(path): return json.loads(path.read_text())


def main():
    from pyulog import ULog
    from pymavlink import mavutil
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--px4",type=Path,default=Path.home()/"PX4-Autopilot")
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    base=Path("output/gazebo")
    final_capture=base/"offboard-supervisor-capture-2026-12-01-v3"
    final_analysis=base/"offboard-supervisor-analysis-2026-12-01-v3"
    old_capture=base/"offboard-supervisor-capture-2026-12-01-v2"
    old_analysis=base/"offboard-supervisor-analysis-2026-12-01-v2-refined"
    previous=read(old_analysis/"comparison.json")
    final=read(final_analysis/"comparison.json")
    protocol=read(final_capture/"declared-protocol.json")
    assert protocol==read(old_capture/"declared-protocol.json")==final["protocol"]==previous["protocol"]
    assert protocol["detection_to_land_api_limit_wall_ms"]==50 and protocol["land_api_to_ack_limit_wall_ms"]==500
    assert protocol["silence_threshold_wall_ms"]==250 and protocol["max_diagnostic_delivery_wall_ms"]==100
    assert not previous["all_declared_checks_passed"]
    assert not previous["cases"]["clean"]["qualification_passed"]
    assert "dispatch_within_declared_limit" in previous["cases"]["native_fault"]["failed_checks"]
    assert previous["cases"]["diagnostic_silence"]["qualification_passed"]
    assert previous["cases"]["owned_px4_exit"]["qualification_passed"]
    assert final["all_declared_checks_passed"]==all(r["qualification_passed"] for r in final["cases"].values())
    assert not final["candidate_promoted"] and not final["airborne_landing_proven"]
    parameters={}
    for label,captures,analysis in (("synchronous",old_capture,old_analysis),("asynchronous",final_capture,final_analysis)):
        source_hashes=read(captures/"source-hashes.json")
        for p,h in source_hashes.items():
            assert sha(captures/"source-at-capture"/p)==h
            if label=="asynchronous": assert sha(Path(p))==h
        parameters[label]={}
        for case,outcome in read(analysis/"comparison.json")["cases"].items():
            folder=captures/case
            events=read(folder/"capture-events.json")
            supervisor=read(folder/"live-supervisor.json")
            observer=read(folder/"offboard-observer.json")
            transport=read(folder/"offboard-transport.json")
            assert events["completed"] and events["ground_only"] and events["arming_commands_sent"]==0
            assert events["exit_codes"]==[0,0,0,0] and not events["pause_schedule_sim_s_wall_ms"]
            assert events.get("diagnostic_environment",{})==({"INSPECTION_RELAY_DELAY":"1"} if case=="native_fault" else {})
            assert not transport["arming_allowed"] and transport["single_io_owner"]
            assert observer["offboard_adapter_connected"] and observer["inherited_hover_pump_exercised"]
            assert not observer["external_pose_feed_enabled"] and not observer["actual_navigation_validated"]
            assert not transport["physical_landing_proven"]
            assert not supervisor["reader_or_worker_errors"] and not supervisor["queue_overflow"] and not transport["errors"]
            assert supervisor["last_native_reset"]==supervisor["last_mavlink_reset"]
            raw=outcome["raw_log_checks"]
            assert raw and all(sha(folder/p)==h for p,h in raw["capture_sha256"].items())
            assert raw["all_recorded_states_unarmed"] and raw["landed_throughout_window"]
            with TemporaryDirectory(prefix="inspection-offboard-audit-") as scratch:
                local=Path(scratch)/"flight.ulg"
                shutil.copyfile(folder/"flight.ulg",local)
                log=ULog(str(local),["vehicle_status"])
            status=log.get_dataset("vehicle_status").data
            assert not any(status["arming_state"]==2) and not any(status["hil_state"])
            parameters[label][case]={k:v for k,v in log.initial_parameters.items() if k.startswith(("EKF2_","IMU_","SENS_IMU"))}
            telemetry=[json.loads(line) for line in (folder/"live-telemetry.jsonl").read_text().splitlines()]
            timeline=[json.loads(line) for line in (folder/"live-events.jsonl").read_text().splitlines()]
            native=[line.strip() for line in (folder/"px4.log").read_text().splitlines() if "SUPERVISOR," in line]
            assert native==[r["record"] for r in telemetry]
            activation=next(r["observed_host_ns"] for r in timeline if r["kind"]=="study_activated")
            end=next(r["observed_host_ns"] for r in timeline if r["kind"]=="study_window_closed")
            active=[r for r in telemetry if activation<=r["processed_host_ns"]<=end and not r["suppressed"]]
            assert stats([r["processed_host_ns"]-parse_line(r["record"])[1][0] for r in active])==outcome["active_native_to_supervisor"]
            if label=="asynchronous":
                audit=supervisor["audit_writer"]
                assert not audit["failed"] and not audit["errors"]
                assert audit["records_written"]==audit["records_enqueued"]==len(telemetry)+len(timeline)
                assert audit["writer_thread_stopped"]
            if transport["stop_request"]:
                request=transport["stop_request"]
                attempt=transport["stop_attempt"]
                assert request["detected_host_ns"]==supervisor["first_fault"]["observed_host_ns"]
                assert len(supervisor["stop_actions"])==transport["messages_sent"]["supervisor_land"]==1
                assert transport["last_mission_send_host_ns"]<=request["enqueued_host_ns"]
                assert transport["detection_to_land_api_ms"]==(attempt["api_completed_host_ns"]-request["detected_host_ns"])/1e6
                assert observer["route_entries_rejected"]>0
                if case=="owned_px4_exit":
                    assert transport["land_ack"] is None and supervisor["transport_ended"] and events["expected_owned_px4_exit"]
                else:
                    assert transport["land_ack"]["result"]==0
            elif label=="asynchronous" and case=="clean":
                assert supervisor["state"]=="OPEN" and not supervisor["faults"]
    baseline_parameters=parameters["synchronous"]["clean"]
    assert all(value==baseline_parameters for batch in parameters.values() for value in batch.values())
    build=base/"imu-live-supervisor-build-2026-12-01"
    metadata=read(build/"build-metadata.json")
    assert sha(build/"bin/px4")==metadata["candidate_binary_sha256"]
    assert all(sha(build/"source"/p)==h for p,h in metadata["changed_source_sha256"].items())
    for captures in (old_capture,final_capture):
        for case in protocol["case_durations_sim_s"]:
            assert read(captures/case/"capture-events.json")["px4_binary_sha256"]==metadata["candidate_binary_sha256"]
    expected={}
    for old in (base/"imu-relay-gate-replay-2026-11-29/evidence",base/"imu-live-supervisor-analysis-2026-12-01/evidence-v3"):
        record=read(old/"completion-validation.json")
        expected[str(old/"diagnostic-source.zip")]=record["source_archive_sha256"]
        for p,value in read(old/"artifact-manifest.json").items():
            if p in expected: assert expected[p]==value["sha256"]
            expected[p]=value["sha256"]
    flight=base/"lidar-east-wall-combined-verification-2026-11-28"
    production=read(flight/"source-hashes.json")
    assert len(production)==32
    expected.update(production)
    flight_validation=read(flight/"completion-validation.json")
    assert not flight_validation["accepted_trial"] and flight_validation["fixed_denominator"]==1788
    expected.update(flight_validation["preserved_hashes"])
    expected[str(flight/"production-source.zip")]=flight_validation["production_archive_sha256"]
    expected.update({str(flight/p):value["sha256"] for p,value in flight_validation["captures"].items()})
    assert all(sha(Path(p))==h for p,h in expected.items())
    assert sha(args.px4/"build/px4_sitl_default/bin/px4")==metadata["installed_binary_sha256"]
    assert subprocess.run(["pgrep","-x","px4"],stdout=subprocess.DEVNULL).returncode==1
    inventory=subprocess.check_output(["ps","-eo","pid,comm,args"],text=True)
    assert not any("gz sim -s -r --headless-rendering" in line or "gz topic -e -t" in line for line in inventory.splitlines())
    preflight=base/"offboard-adapter-async-preflight-2026-12-01/tests.log"
    assert "Ran 35 tests" in preflight.read_text() and "\nOK\n" in preflight.read_text()
    initial_capture=base/"offboard-supervisor-capture-2026-12-01"
    assert not read(initial_capture/"batch-interruption.json")["batch_completed"]
    assert read(initial_capture/"clean/capture-events.json")["completed"]
    folders=[base/name for name in ("offboard-supervisor-capture-2026-12-01","offboard-supervisor-capture-2026-12-01-v2",
        "offboard-supervisor-capture-2026-12-01-v3","offboard-supervisor-analysis-2026-12-01-v2",
        "offboard-supervisor-analysis-2026-12-01-v2-refined","offboard-supervisor-analysis-2026-12-01-v3",
        "offboard-adapter-preflight-2026-12-01","offboard-adapter-async-preflight-2026-12-01")]
    manifest={str(p):dict(bytes=p.stat().st_size,sha256=sha(p)) for folder in folders for p in folder.rglob("*")
        if p.is_file() and not p.is_symlink() and args.output not in p.parents}
    (args.output/"artifact-manifest.json").write_text(json.dumps(manifest,indent=2)+"\n")
    (args.output/"parameters.json").write_text(json.dumps(parameters,indent=2)+"\n")
    sources=[Path("gazebo")/p for p in ("supervised_offboard.py","async_audit_writer.py","capture_supervised_offboard.py",
        "live_imu_supervisor.py","live_supervisor_observer.py","capture_imu_delivery.py","imu_integrity_monitor.py",
        "analyze_supervised_offboard.py","analyze_live_supervisor.py","analyze_imu_delivery.py","analyze_relay_trace.py",
        "check_supervised_offboard.py")]
    sources += [Path("tests")/p for p in ("test_supervised_offboard.py","test_async_audit_writer.py","test_live_imu_supervisor.py",
        "test_live_supervisor_observer.py","test_imu_integrity_monitor.py","test_relay_trace.py")]
    sources += [Path(p) for p in ("drone_inspection/gps_denied_hover.py","drone_inspection/sitl_route.py","README.md",
        "docs/project-direction.md","docs/offboard-supervision-2026-12-01.md")]
    archive=args.output/"diagnostic-source.zip"
    with zipfile.ZipFile(archive,"x",compression=zipfile.ZIP_DEFLATED) as z:
        for p in sources: z.write(p,"project/"+p.as_posix())
        for captures in (initial_capture,old_capture,final_capture):
            for p in (captures/"source-at-capture").rglob("*"):
                if p.is_file(): z.write(p,f"captures/{captures.name}/"+p.relative_to(captures).as_posix())
            for name in ("source-hashes.json","declared-protocol.json"): z.write(captures/name,f"captures/{captures.name}/{name}")
        library=Path(inspect.getsourcefile(mavutil))
        z.write(library,"installed-pymavlink/mavutil.py")
        z.write(preflight,"preflight-tests.log")
        for p in args.output.glob("*.json"): z.write(p,p.name)
    with zipfile.ZipFile(archive) as z: assert z.testzip() is None
    validation=dict(integrity_checks_passed=True,final_batch_qualification_passed=final["all_declared_checks_passed"],
        final_failed_checks={case:r["failed_checks"] for case,r in final["cases"].items()},
        earlier_failed_batch_preserved=True,initial_wrapper_interruption_preserved=True,
        native_cases_captured_this_continuation=9,final_batch_cases=4,focused_tests_passed=35,
        opt_in_offboard_adapter_connected=True,historical_runner_changed=False,production_files_unchanged=32,
        audit_logging_separated_from_fault_processing=True,arming_commands_sent=0,airborne_runs=0,
        physical_landing_proven=False,clearance_pass_established=False,candidate_promoted=False,
        native_timeout_changed=False,freshness_thresholds_changed=False,
        coverage_denominator=1788,coverage_floor=1771,best_passing_confirmed=1785,
        handoff_prompt_unchanged=True,original_recordings_and_archives_unchanged=True,
        preserved_files_rechecked=len(expected),no_remaining_simulator_processes=True,
        source_archive_sha256=sha(archive),source_archive_crc_passed=True,artifact_files=len(manifest),
        limitations="Unarmed inherited pump/route-entry and stop dispatch only; full mission startup, airborne stopping, mode transition and actual clearance remain unqualified.")
    (args.output/"completion-validation.json").write_text(json.dumps(validation,indent=2)+"\n")
    print(json.dumps(validation,indent=2))


if __name__=="__main__": main()
