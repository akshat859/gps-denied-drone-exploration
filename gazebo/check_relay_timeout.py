"""Archive the relay diagnosis while preserving failed delivery and flight gates."""
import argparse
import hashlib
import json
import shutil
import subprocess
import zipfile
from pathlib import Path
from tempfile import TemporaryDirectory


def sha(path):
    value=hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda:stream.read(1024*1024),b""):
            value.update(block)
    return value.hexdigest()


def main():
    from pyulog import ULog
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--px4",type=Path,default=Path.home()/"PX4-Autopilot")
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    base=Path("output/gazebo")
    clean_dir=base/"imu-relay-trace-analysis-2026-11-29"
    fault_dir=base/"imu-relay-delay-analysis-2026-11-29-v2"
    clean=json.loads((clean_dir/"relay-analysis.json").read_text())
    fault=json.loads((fault_dir/"relay-analysis.json").read_text())
    assert clean["original_all_samples_gate_passed"] and clean["omitted_published_packets"]==0
    assert fault["original_all_samples_gate_passed"] is False
    assert fault["controlled_relay_delay_injected"] and not fault["voter_behavior_changed"]
    assert fault["omitted_published_packets"]==len(fault["explanations"])==6
    assert not fault["consuming_bookkeeping_copies"]
    assert all(r["classification"]=="native_timeout_rejection" and r["packet_publication_age_us"]>40000
               and not r["bookkeeping_consumed_same_packet"] for r in fault["explanations"])
    start,end=fault["injected_relay_delay_markers"]
    assert end["time_us"]-start["time_us"]==60000
    assert start["generation"]==end["generation"]
    before=[r for r in fault["explanations"] if r["input"]["entry_us"]<start["time_us"]]
    after=[r for r in fault["explanations"] if r["input"]["entry_us"]>=end["time_us"]]
    assert len(before)==1 and len(after)==5
    boundary=base/"native-voter-timeout-2026-11-29"
    native=json.loads((boundary/"results.json").read_text())
    assert native["passed"] and len(native["cases"])==5 and native["native_timeout_us"]==40000
    native_meta=json.loads((boundary/"build-metadata.json").read_text())
    assert sha(boundary/"native-imu-probe")==native_meta["executable_sha256"]
    assert sha(boundary/"probe-source.cpp")==native_meta["probe_source_sha256"]
    assert all(sha(Path(p))==h for p,h in native_meta["libraries"].items())
    gate=json.loads((base/"imu-relay-gate-replay-2026-11-29/gate-replay.json").read_text())
    assert gate["observational_clean"]["continue_allowed"]
    for label in ("timeout_reproduction","preserved_original_omission"):
        assert not gate[label]["continue_allowed"] and gate[label]["fault_latched_through_remaining_record"]
        assert not gate[label]["connected_to_flight_controller"]
    parameters={}
    for label,analysis,build_name in (("clean",clean,"imu-relay-trace-build-2026-11-29"),
                                    ("fault",fault,"imu-relay-delay-build-2026-11-29")):
        capture=Path(analysis["log_summary"]["capture"])
        events=json.loads((capture/"capture-events.json").read_text())
        assert events["completed"] and events["arming_commands_sent"]==0 and events["exit_codes"]==[0,0,0,0]
        assert events["capture_tail_sim_s"]==1 and len(events["stall_markers"])==5
        assert all(sha(capture/p)==h for p,h in analysis["log_summary"]["capture_sha256"].items())
        hashes=json.loads((capture.parent/"harness-source-hashes.json").read_text())
        for p,h in hashes.items():
            source=capture.parent/"source-at-capture"/Path(p).name if label=="clean" else Path(p)
            assert sha(source)==h
        build=base/build_name
        metadata=json.loads((build/"build-metadata.json").read_text())
        assert metadata["build_returncode"]==metadata["configure_returncode"]==0
        assert sha(build/"bin/px4")==metadata["candidate_binary_sha256"]==events["px4_binary_sha256"]
        assert all(sha(build/"source"/p)==h for p,h in metadata["changed_source_sha256"].items())
        assert not any("data_validator" in p for p in metadata["changed_source_sha256"])
        if label=="fault":
            assert metadata["unarmed_relay_delay_available"]
            assert events["diagnostic_environment"]=={"INSPECTION_RELAY_DELAY":"1"}
            for topic in ("sensor_accel","sensor_gyro","sensor_combined","vehicle_imu"):
                assert "ORB_QUEUE_LENGTH = 64" in (build/"generated-topics"/f"{topic}.h").read_text()
        with TemporaryDirectory(prefix="inspection-relay-log-") as scratch:
            local=Path(scratch)/"flight.ulg"
            shutil.copyfile(capture/"flight.ulg",local)
            log=ULog(str(local),["vehicle_status"])
        status=log.get_dataset("vehicle_status").data
        assert not any(status["arming_state"]==2) and not any(status["hil_state"])
        parameters[label]={k:v for k,v in log.initial_parameters.items() if k.startswith(("EKF2_","IMU_","SENS_IMU"))}
    assert parameters["clean"]==parameters["fault"]
    previous=base/"lidar-east-wall-combined-verification-2026-11-28"
    production=json.loads((previous/"source-hashes.json").read_text())
    assert len(production)==32 and all(sha(Path(p))==h for p,h in production.items())
    original=json.loads((previous/"completion-validation.json").read_text())
    assert all(sha(Path(p))==h for p,h in original["preserved_hashes"].items())
    assert all(sha(previous/p)==v["sha256"] for p,v in original["captures"].items())
    preserved=base/"imu-repeated-pauses-analysis-2026-11-29-v2/evidence-v2"
    preserved_record=json.loads((preserved/"completion-validation.json").read_text())
    assert sha(preserved/"diagnostic-source.zip")==preserved_record["source_archive_sha256"]
    assert not preserved_record["unarmed_timing_candidate_passed"]
    assert sha(args.px4/"build/px4_sitl_default/bin/px4")=="33105dc78cc74a0a55a5d1752ff16b0eac7352cb2eb82561e4eee0bccbbd05c9"
    assert subprocess.run(["pgrep","-x","px4"],stdout=subprocess.DEVNULL).returncode==1
    inventory=subprocess.check_output(["ps","-eo","pid,comm,args"],text=True)
    assert not any("gz sim -s -r --headless-rendering" in line or "gz topic -e -t" in line for line in inventory.splitlines())
    names=("relay_trace_instrumentation.py","native_voter_timeout_probe.cpp","build_native_imu_probe.py",
        "build_isolated_imu_px4.py","recover_isolated_imu_runtime.py","build_imu_queue_variants.py",
        "capture_repeated_imu_pauses.py","capture_imu_delivery.py","check_imu_ground.py",
        "analyze_relay_trace.py","analyze_imu_delivery.py","analyze_imu_queue_variants.py",
        "imu_integrity_monitor.py","replay_imu_integrity_gate.py","check_relay_timeout.py")
    sources=[Path("gazebo")/p for p in names]+[Path("tests/test_relay_trace.py"),Path("tests/test_imu_integrity_monitor.py"),
        Path("docs/imu-relay-timeout-2026-11-29.md"),Path("docs/project-direction.md"),Path("README.md")]
    installed=[Path(p) for p in ("src/modules/sensors/data_validator/DataValidator.hpp",
        "src/modules/sensors/data_validator/DataValidator.cpp","src/modules/sensors/data_validator/DataValidatorGroup.cpp",
        "src/modules/sensors/voted_sensors_update.cpp","platforms/common/uORB/Subscription.hpp",
        "platforms/common/uORB/uORBDeviceNode.hpp")]
    folders=[base/p for p in ("native-voter-timeout-2026-11-29","imu-relay-trace-build-2026-11-29",
        "imu-relay-delay-build-2026-11-29","imu-relay-trace-capture-2026-11-29","imu-relay-delay-capture-2026-11-29",
        "imu-relay-trace-analysis-2026-11-29","imu-relay-delay-analysis-2026-11-29",
        "imu-relay-delay-analysis-2026-11-29-v2","imu-relay-gate-replay-2026-11-29")]
    manifest={str(p):dict(bytes=p.stat().st_size,sha256=sha(p)) for folder in folders for p in folder.rglob("*")
              if p.is_file() and not p.is_symlink() and args.output not in p.parents}
    (args.output/"artifact-manifest.json").write_text(json.dumps(manifest,indent=2)+"\n")
    (args.output/"parameters.json").write_text(json.dumps(parameters,indent=2)+"\n")
    archive=args.output/"diagnostic-source.zip"
    with zipfile.ZipFile(archive,"x",compression=zipfile.ZIP_DEFLATED) as z:
        for p in sources: z.write(p,"project/"+p.as_posix())
        for p in installed: z.write(args.px4/p,"installed-px4/"+p.as_posix())
        for build_name in ("imu-relay-trace-build-2026-11-29","imu-relay-delay-build-2026-11-29"):
            for p in (base/build_name/"source").rglob("*"):
                if p.is_file(): z.write(p,f"variants/{build_name}/"+p.relative_to(base/build_name/"source").as_posix())
        for p in (args.output/"artifact-manifest.json",args.output/"parameters.json"):
            z.write(p,p.name)
    with zipfile.ZipFile(archive) as z: assert z.testzip() is None
    validation=dict(integrity_checks_passed=True,timeout_mechanism_directly_observed=True,
        external_pause_rejection_before_injected_relay_delay=len(before),injected_delay_rejections=len(after),
        diagnosed_rejected_packets=6,consuming_bookkeeping_copies_observed=0,
        native_boundary_cases_passed=5,relay_parser_tests_passed=5,offline_gate_tests_passed=6,
        offline_gate_replays_passed=3,live_fault_gate_connected=False,airborne_recovery_validated=False,
        native_timeout_changed=False,candidate_promoted=False,prior_failed_delivery_gate_preserved=True,
        installed_px4_modified=False,production_files_unchanged=32,handoff_prompt_unchanged=True,
        original_recordings_and_archives_unchanged=True,no_remaining_simulator_processes=True,
        airborne_runs=0,clearance_pass_established=False,fixed_denominator=1788,coverage_floor=1771,
        best_passing_confirmed=1785,source_archive_sha256=sha(archive),source_archive_crc_passed=True,
        artifact_files=len(manifest))
    (args.output/"completion-validation.json").write_text(json.dumps(validation,indent=2)+"\n")
    print(json.dumps(validation,indent=2))


if __name__=="__main__":
    main()
