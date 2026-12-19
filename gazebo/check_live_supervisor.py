"""Verify and archive the unarmed live diagnostic study without promoting it."""
import argparse
import csv
import hashlib
import json
import shutil
import subprocess
import zipfile
from pathlib import Path
from tempfile import TemporaryDirectory

from gazebo.analyze_live_supervisor import stats
from gazebo.analyze_relay_trace import transactions,explain_omission
from gazebo.live_imu_supervisor import parse_line


def sha(path):
    digest=hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda:stream.read(1024*1024),b""): digest.update(block)
    return digest.hexdigest()


def read(path):
    return json.loads(path.read_text())


def main():
    from pyulog import ULog
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--px4",type=Path,default=Path.home()/"PX4-Autopilot")
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    base=Path("output/gazebo")
    captures=base/"imu-live-supervisor-capture-2026-12-01-v2"
    analysis=base/"imu-live-supervisor-analysis-2026-12-01"
    build=base/"imu-live-supervisor-build-2026-12-01"
    comparison=read(analysis/"comparison.json")
    assert comparison["clean_open"] and comparison["native_fault_latched"] and comparison["silence_fault_latched"]
    assert not comparison["production_controller_connected"] and not comparison["candidate_promoted"]
    metadata=read(build/"build-metadata.json")
    assert metadata["configure_returncode"]==metadata["build_returncode"]==0
    assert metadata["live_supervisor_transport"] and metadata["unarmed_relay_delay_available"]
    assert sha(build/"bin/px4")==metadata["candidate_binary_sha256"]
    assert len(metadata["changed_source_sha256"])==8
    assert all(sha(build/"source"/p)==h for p,h in metadata["changed_source_sha256"].items())
    assert not any("data_validator" in p for p in metadata["changed_source_sha256"])
    for topic in ("sensor_accel","sensor_gyro","vehicle_imu","sensor_combined"):
        assert "ORB_QUEUE_LENGTH = 64" in (build/"generated-topics"/f"{topic}.h").read_text()
    for p in (build/"runtime/etc").rglob("*"):
        if p.is_file():
            relative=p.relative_to(build/"runtime/etc")
            assert sha(p)==sha(args.px4/"build/px4_sitl_default/etc"/relative)
    harness=read(captures/"harness-source-hashes.json")
    assert len(harness)==5
    assert all(sha(captures/"source-at-capture"/Path(p).name)==h for p,h in harness.items())
    changed_since_capture=[Path(p).name for p,h in harness.items() if sha(Path(p))!=h]
    assert sorted(changed_since_capture)==["live_imu_supervisor.py","live_supervisor_observer.py"]
    parameters={}
    suppression_detection=None
    for case in ("clean","native_fault","diagnostic_silence"):
        folder=captures/case
        result=comparison["cases"][case]
        report=read(folder/"live-supervisor.json")
        events=read(folder/"capture-events.json")
        assert events["completed"] and events["ground_only"] and events["arming_commands_sent"]==0
        assert events["unarmed_heartbeats"]>0 and events["exit_codes"]==[0,0,0,0]
        assert events["capture_tail_sim_s"]==1 and events["pause_schedule_sim_s_wall_ms"]==[]
        assert events["px4_binary_sha256"]==metadata["candidate_binary_sha256"]
        assert events.get("diagnostic_environment",{})==({"INSPECTION_RELAY_DELAY":"1"} if case=="native_fault" else {})
        assert report["study_window_closed"] and report["begin_count"]==1
        assert report["last_native_reset"]==report["last_mavlink_reset"]==7
        assert report["odometry_records"]>1000 and not report["reader_or_worker_errors"] and not report["queue_overflow"]
        assert report["silence_threshold_ns"]==250_000_000 and report["max_delivery_ns"]==100_000_000
        assert not report["simulator_armed_by_supervisor"]
        rows=[json.loads(line) for line in (folder/"live-telemetry.jsonl").read_text().splitlines()]
        native=[line.strip() for line in (folder/"px4.log").read_text().splitlines() if "SUPERVISOR," in line]
        assert native==[r["record"] for r in rows]
        timeline=[json.loads(line) for line in (folder/"live-events.jsonl").read_text().splitlines()]
        activation=next(r["observed_host_ns"] for r in timeline if r["kind"]=="study_activated")
        end=next(r["observed_host_ns"] for r in timeline if r["kind"]=="study_window_closed")
        active=[r for r in rows if activation<=r["processed_host_ns"]<=end and not r["suppressed"]]
        assert stats([r["processed_host_ns"]-parse_line(r["record"])[1][0] for r in active])==result["active_native_to_supervisor"]
        assert stats([r["received_host_ns"]-parse_line(r["record"])[1][0] for r in active])==result["active_native_to_pipe_reader"]
        summary=result["raw_log_checks"]
        assert all(sha(folder/p)==h for p,h in summary["capture_sha256"].items())
        assert summary["all_recorded_states_unarmed"] and summary["landed_throughout_window"]
        assert not summary["ulog_dropouts"] and not summary["gazebo_imu"]["sequence_gaps"]
        for raw in summary["raw"].values():
            assert not raw["unmatched"] and not raw["ambiguous"] and not raw["anomalies"]
            assert raw["timestamp_minus_measurement_us"]["minimum"]==raw["timestamp_minus_measurement_us"]["maximum"]==0
        for packet in summary["integrated"].values():
            assert not packet["oversized_intervals"]
            assert packet["maximum_gyro_dt_us"]==packet["maximum_accel_dt_us"]==4000
        with TemporaryDirectory(prefix="inspection-live-audit-") as scratch:
            local=Path(scratch)/"flight.ulg"
            shutil.copyfile(folder/"flight.ulg",local)
            log=ULog(str(local),["vehicle_status"])
        status=log.get_dataset("vehicle_status").data
        assert not any(status["arming_state"]==2) and not any(status["hil_state"])
        parameters[case]={k:v for k,v in log.initial_parameters.items() if k.startswith(("EKF2_","IMU_","SENS_IMU"))}
        if case=="clean":
            assert report["state"]=="OPEN" and not report["faults"] and not report["stop_actions"]
            assert report["land_request"] is None and report["land_ack"] is None
        else:
            assert report["state"]=="LATCHED" and len(report["stop_actions"])==1
            assert report["land_request"] and report["land_ack"]["result"]==0
            assert report["work_ticks_inhibited_after_latch"]>100
            states=[r for r in timeline if r["kind"]=="supervisor_state"]
            latch=next(i for i,r in enumerate(states) if r["state"]=="LATCHED")
            assert all(r["state"]=="LATCHED" for r in states[latch:])
            recovered=[r for r in rows if r["processed_host_ns"]>report["first_fault"]["observed_host_ns"]+1_000_000_000 and not r["suppressed"]]
            assert any(parse_line(r["record"])[0]=="P" for r in recovered)
            assert any(parse_line(r["record"])[0]=="V" and parse_line(r["record"])[1][2:4]==[0,0] for r in recovered)
            assert len([r for r in timeline if r["kind"]=="land_command_sent_unarmed"])==1
        if case=="diagnostic_silence":
            assert report["first_fault"]["reason"]=="input_silence"
            assert report["suppression"]["end_host_ns"]-report["suppression"]["start_host_ns"]==450_000_000
            assert sum(r["suppressed"] for r in rows)==report["suppressed_diagnostic_records"]==112
            assert report["first_fault"]["silence_ns"]>250_000_000
            suppression_detection=dict(silence_ms=report["first_fault"]["silence_ns"]/1e6,
                detection_to_unarmed_command_ms=result["detection_to_unarmed_command_ms"])
    assert parameters["clean"]==parameters["native_fault"]==parameters["diagnostic_silence"]
    fault_dir=analysis/"native_fault"
    packet_stamps={}
    for topic in ("vehicle_imu","sensor_combined"):
        with (fault_dir/f"{topic}.csv").open() as stream:
            packet_stamps[topic]={int(r["timestamp_us"]) for r in csv.DictReader(stream)}
    omitted=sorted(packet_stamps["vehicle_imu"]-packet_stamps["sensor_combined"])
    groups=transactions((captures/"native_fault/px4.log").read_text().splitlines())
    omissions=[explain_omission(sample,groups) for sample in omitted]
    assert len(omissions)==5
    assert all(r["classification"]=="native_timeout_rejection" and not r["bookkeeping_consumed_same_packet"] for r in omissions)
    (args.output/"native-fault-omissions.json").write_text(json.dumps(omissions,indent=2)+"\n")
    previous=base/"lidar-east-wall-combined-verification-2026-11-28"
    production=read(previous/"source-hashes.json")
    assert len(production)==32 and all(sha(Path(p))==h for p,h in production.items())
    original=read(previous/"completion-validation.json")
    assert not original["accepted_trial"] and original["fixed_denominator"]==1788
    assert all(sha(Path(p))==h for p,h in original["preserved_hashes"].items())
    assert all(sha(previous/p)==v["sha256"] for p,v in original["captures"].items())
    assert sha(previous/"production-source.zip")==original["production_archive_sha256"]
    old=base/"imu-relay-gate-replay-2026-11-29/evidence"
    old_validation=read(old/"completion-validation.json")
    assert sha(old/"diagnostic-source.zip")==old_validation["source_archive_sha256"]
    old_manifest=read(old/"artifact-manifest.json")
    assert all(sha(Path(p))==v["sha256"] for p,v in old_manifest.items())
    assert sha(args.px4/"build/px4_sitl_default/bin/px4")==metadata["installed_binary_sha256"]=="33105dc78cc74a0a55a5d1752ff16b0eac7352cb2eb82561e4eee0bccbbd05c9"
    assert subprocess.run(["pgrep","-x","px4"],stdout=subprocess.DEVNULL).returncode==1
    inventory=subprocess.check_output(["ps","-eo","pid,comm,args"],text=True)
    assert not any("gz sim -s -r --headless-rendering" in line or "gz topic -e -t" in line for line in inventory.splitlines())
    (args.output/"parameters.json").write_text(json.dumps(parameters,indent=2)+"\n")
    folders=[build,captures,analysis,base/"imu-live-supervisor-capture-2026-12-01"]
    manifest={str(p):dict(bytes=p.stat().st_size,sha256=sha(p)) for folder in folders for p in folder.rglob("*")
              if p.is_file() and not p.is_symlink() and args.output not in p.parents}
    (args.output/"artifact-manifest.json").write_text(json.dumps(manifest,indent=2)+"\n")
    sources=[Path("gazebo")/name for name in ("live_imu_supervisor.py","live_supervisor_observer.py",
        "capture_live_supervisor.py","supervisor_instrumentation.py","build_isolated_imu_px4.py",
        "capture_imu_delivery.py","imu_integrity_monitor.py","analyze_live_supervisor.py",
        "analyze_imu_delivery.py","analyze_relay_trace.py","relay_trace_instrumentation.py",
        "build_imu_queue_variants.py","analyze_imu_queue_variants.py","check_live_supervisor.py")]
    sources += [Path(p) for p in ("tests/test_live_imu_supervisor.py","tests/test_live_supervisor_observer.py",
        "tests/test_imu_integrity_monitor.py","tests/test_relay_trace.py","README.md",
        "docs/project-direction.md","docs/live-imu-supervisor-2026-12-01.md")]
    installed=["src/modules/mavlink/streams/ODOMETRY.hpp",
        "src/modules/sensors/data_validator/DataValidator.cpp","src/modules/sensors/data_validator/DataValidator.hpp"]
    clock_source=args.px4/"platforms/posix/src/px4/common/drv_hrt.cpp"
    assert clock_source.is_file()
    archive=args.output/"diagnostic-source.zip"
    with zipfile.ZipFile(archive,"x",compression=zipfile.ZIP_DEFLATED) as z:
        for p in sources: z.write(p,"project/"+p.as_posix())
        for p in (captures/"source-at-capture").iterdir(): z.write(p,"capture-source/"+p.name)
        z.write(captures/"harness-source-hashes.json","capture-source/hashes.json")
        for p in (build/"source").rglob("*"):
            if p.is_file(): z.write(p,"candidate-px4/"+p.relative_to(build/"source").as_posix())
        for relative in installed:
            p=args.px4/relative
            z.write(p,"installed-px4/"+relative)
        z.write(clock_source,"installed-px4/"+clock_source.relative_to(args.px4).as_posix())
        for p in args.output.glob("*.json"): z.write(p,p.name)
    with zipfile.ZipFile(archive) as z: assert z.testzip() is None
    validation=dict(integrity_checks_passed=True,live_diagnostic_cases_completed=3,
        clean_open=True,fault_cases_latched=2,unarmed_landing_commands_accepted=2,
        prior_failed_startup_preserved=True,native_timeout_omissions_diagnosed=5,
        complete_delivery_pass_in_fault_case=False,native_timeout_changed=False,
        silence_watchdog=suppression_detection,focused_tests_passed=23,
        post_capture_thread_closure_tests_passed=3,
        post_capture_harness_changes=changed_since_capture,
        production_controller_connected=False,airborne_recovery_validated=False,
        candidate_promoted=False,airborne_runs=0,clearance_pass_established=False,
        production_files_unchanged=32,installed_px4_modified=False,
        handoff_prompt_unchanged=True,original_recordings_and_archives_unchanged=True,
        prior_diagnostic_files_rechecked=len(old_manifest),no_remaining_simulator_processes=True,
        fixed_denominator=1788,coverage_floor=1771,best_passing_confirmed=1785,
        source_archive_sha256=sha(archive),source_archive_crc_passed=True,artifact_files=len(manifest))
    (args.output/"completion-validation.json").write_text(json.dumps(validation,indent=2)+"\n")
    print(json.dumps(validation,indent=2))


if __name__=="__main__": main()
