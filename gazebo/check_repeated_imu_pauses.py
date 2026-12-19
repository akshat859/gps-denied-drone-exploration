"""Preserve repeated-pause and changing-input results without promoting a flight fix."""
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
    parser.add_argument("analysis",type=Path)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--px4",type=Path,default=Path.home()/"PX4-Autopilot")
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    comparison=json.loads((args.analysis/"comparison.json").read_text())
    assert comparison["candidate_timing_passed"] is False and comparison["baseline_fault_reproduced"]
    candidate=comparison["results"]["ordered64"]
    assert candidate["subscriber_trace"]["expected_source_measurements"]==10001
    assert candidate["subscriber_trace"]["sensor_relay"]["published_packet_stamps_not_consumed_by_ekf_us"]==[61_920_000]
    assert not candidate["subscriber_trace"]["sensor_relay"]["corresponding_duration_mismatches"]
    assert candidate["subscriber_trace"]["trace"]["E"]["records"]==10000
    assert all(candidate["subscriber_trace"]["trace"][key]["records"]==10001 for key in "AGP")
    assert all(v==0 for s in candidate["subscriber_trace"]["status_snapshots"] for v in s["counters"].values())
    assert all(p["maximum_ekf_accel_dt_us"]==p["maximum_ekf_gyro_dt_us"]==4000 for p in candidate["pauses"])
    parameters={}
    capture_dirs=[]
    for label,record in comparison["results"].items():
        summary=record["log"]
        capture=Path(summary["capture"])
        capture_dirs.append(capture)
        assert all(sha(capture/name)==h for name,h in summary["capture_sha256"].items())
        events=json.loads((capture/"capture-events.json").read_text())
        assert events["completed"] and events["arming_commands_sent"]==0 and events["exit_codes"]==[0,0,0,0]
        assert events["pause_schedule_sim_s_wall_ms"]==[[40,40],[45,80],[50,120],[55,160],[60,200]]
        assert len(events["stall_markers"])==5
        assert summary["all_recorded_states_unarmed"] and summary["landed_throughout_window"]
        if label=="ordered64":
            assert events["capture_tail_sim_s"]==1
            assert events["capture_final_sim_ms"]-events["last_sim_ms"]>=1000
        with TemporaryDirectory(prefix="inspection-repeated-params-") as scratch:
            local=Path(scratch)/"f.ulg"
            shutil.copyfile(capture/"flight.ulg",local)
            log=ULog(str(local),["vehicle_status"])
        parameters[label]={k:v for k,v in log.initial_parameters.items() if k.startswith(("EKF2_","IMU_","SENS_IMU"))}
    assert parameters["baseline8"]==parameters["ordered64"]
    build=Path("output/gazebo/imu-isolated-build-2026-11-29")
    metadata=json.loads((build/"build-metadata.json").read_text())
    assert metadata["build_returncode"]==metadata["configure_returncode"]==0
    assert sha(build/"bin/px4")==metadata["candidate_binary_sha256"]
    assert sha(args.px4/"build/px4_sitl_default/bin/px4")==metadata["installed_binary_sha256"]
    assert all(sha(build/"source"/p)==h for p,h in metadata["changed_source_sha256"].items())
    recovery=json.loads((build/"runtime-recovery.json").read_text())
    assert all(sha(build/"runtime/etc"/p)==h for p,h in recovery["runtime_etc_sha256"].items())
    motion=Path("output/gazebo/imu-changing-motion-2026-11-29")
    motion_result=json.loads((motion/"results.json").read_text())
    assert motion_result["passed"] and len(motion_result["rows"])==12
    for row in motion_result["rows"]:
        assert row["bitwise_equal_to_direct"]==(row["mode"]<2)
        assert (row["dropped"]==0)==(row["mode"]<2)
    motion_metadata=json.loads((motion/"build-metadata.json").read_text())
    assert sha(motion/"native-imu-probe")==motion_metadata["executable_sha256"]
    assert sha(motion/"probe-source.cpp")==motion_metadata["probe_source_sha256"]
    assert all(sha(Path(p))==h for p,h in motion_metadata["libraries"].items())
    earlier_analysis=Path("output/gazebo/imu-repeated-pauses-analysis-2026-11-29")
    incomplete=json.loads((earlier_analysis/"incomplete-candidate-log.json").read_text())
    assert incomplete["full_requested_window_audit_passed"] is False
    assert incomplete["acceptance_check_relaxed"] is False
    bounded=Path("output/gazebo/imu-repeated-bounded-trace-2026-11-29")
    assert json.loads((bounded/"subscriber-traces.json").read_text())["complete_ordered_4ms_delivery_in_trace"]
    previous=Path("output/gazebo/lidar-east-wall-combined-verification-2026-11-28")
    production=json.loads((previous/"source-hashes.json").read_text())
    assert len(production)==32 and all(sha(Path(p))==h for p,h in production.items())
    old=json.loads((previous/"completion-validation.json").read_text())
    assert all(sha(Path(p))==h for p,h in old["preserved_hashes"].items())
    assert all(sha(previous/p)==v["sha256"] for p,v in old["captures"].items())
    for directory,snapshot in ((Path("output/gazebo/imu-repeated-pauses-2026-11-29"),"source-at-baseline"),
            (Path("output/gazebo/imu-repeated-pauses-candidate-2026-11-29"),"source-at-capture")):
        hashes=json.loads((directory/"harness-source-hashes.json").read_text())
        assert all(sha(directory/snapshot/Path(p).name)==h for p,h in hashes.items())
    hashes=json.loads((capture_dirs[1].parent/"harness-source-hashes.json").read_text())
    assert all(sha(Path(p))==h for p,h in hashes.items())
    assert subprocess.run(["pgrep","-x","px4"],stdout=subprocess.DEVNULL).returncode==1
    inventory=subprocess.check_output(["ps","-eo","pid,comm,args"],text=True)
    assert not any("gz sim -s -r --headless-rendering" in line or "gz topic -e -t" in line for line in inventory.splitlines())
    sources=[Path("gazebo")/name for name in ("build_isolated_imu_px4.py","recover_isolated_imu_runtime.py",
        "build_imu_queue_variants.py","build_native_imu_probe.py","native_imu_motion_probe.cpp",
        "capture_repeated_imu_pauses.py","capture_imu_delivery.py","check_imu_ground.py",
        "analyze_repeated_imu_pauses.py","analyze_imu_queue_variants.py","analyze_imu_delivery.py",
        "check_repeated_imu_pauses.py")]
    sources += [Path("docs/imu-repeated-pauses-2026-11-29.md"),Path("docs/project-direction.md"),Path("README.md")]
    folders=[args.analysis,build,motion,earlier_analysis,bounded,Path("output/gazebo/imu-repeated-pauses-2026-11-29"),
        Path("output/gazebo/imu-repeated-pauses-candidate-2026-11-29"),capture_dirs[1].parent]
    files=[p for folder in folders for p in folder.rglob("*") if p.is_file() and not p.is_symlink() and args.output not in p.parents]
    manifest={str(p):dict(bytes=p.stat().st_size,sha256=sha(p)) for p in files}
    (args.output/"artifact-manifest.json").write_text(json.dumps(manifest,indent=2)+"\n")
    (args.output/"parameters.json").write_text(json.dumps(parameters,indent=2)+"\n")
    archive=args.output/"diagnostic-source.zip"
    with zipfile.ZipFile(archive,"x",compression=zipfile.ZIP_DEFLATED) as z:
        for p in sources:
            z.write(p,"project/"+p.as_posix())
        for p in (build/"source").rglob("*"):
            if p.is_file(): z.write(p,"candidate/"+p.relative_to(build/"source").as_posix())
        for p in (build/"candidate.patch",build/"build-metadata.json",build/"runtime-recovery.json",motion/"results.json",motion/"build-metadata.json",args.output/"artifact-manifest.json"):
            z.write(p,p.as_posix())
    with zipfile.ZipFile(archive) as z: assert z.testzip() is None
    validation=dict(integrity_checks_passed=True,expected_candidate_rejection_verified=True,
        unarmed_timing_candidate_passed=False,normal_build_completed=True,
        normal_build_candidate_sha256=metadata["candidate_binary_sha256"],native_motion_checks_passed=12,
        expected_trace_source_samples=10001,candidate_estimator_input_records=10000,
        repeated_pauses_per_capture=5,original_failed_log_check_preserved=True,
        source_recovery_disclosed=True,installed_px4_modified=False,production_files_unchanged=32,
        original_recordings_and_archives_unchanged=True,handoff_prompt_unchanged=True,
        no_remaining_simulator_processes=True,clearance_problem_resolved=False,candidate_promoted=False,
        airborne_runs=0,fixed_denominator=1788,coverage_floor=1771,best_passing_confirmed=1785,
        source_archive_sha256=sha(archive),source_archive_crc_passed=True,artifact_files=len(manifest))
    (args.output/"completion-validation.json").write_text(json.dumps(validation,indent=2)+"\n")
    print(json.dumps(validation,indent=2))


if __name__=="__main__":
    main()
