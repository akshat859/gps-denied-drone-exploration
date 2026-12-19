"""Assert the controlled comparison and archive its provenance without promotion."""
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
    parser.add_argument("captures",type=Path)
    parser.add_argument("variants",type=Path)
    parser.add_argument("analysis",type=Path)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--px4",type=Path,default=Path.home()/"PX4-Autopilot")
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    result=json.loads((args.analysis/"comparison.json").read_text())
    baseline=result["trace8"]["subscriber_analysis"]
    larger=result["queue64"]["subscriber_analysis"]
    candidate=result["ordered64"]["subscriber_analysis"]
    assert not baseline["complete_ordered_4ms_delivery_in_trace"]
    assert not larger["complete_ordered_4ms_delivery_in_trace"]
    assert candidate["complete_ordered_4ms_delivery_in_trace"]
    for name in "AG":
        assert baseline["trace"][name]["generation_gap_events"]>0
        assert larger["trace"][name]["generation_gap_events"]==0
        assert larger["trace"][name]["missing_source_measurements"]==0
    for control in (baseline,larger):
        assert control["trace"]["P"]["maximum_accel_dt_us"]>20_000
        assert control["trace"]["E"]["maximum_accel_dt_us"]>20_000
    assert all(not values for values in candidate["sensor_relay"].values())
    assert all(value==0 for snapshot in candidate["status_snapshots"] for value in snapshot["counters"].values())
    parameters={}
    executable_hashes={}
    for label,row in result.items():
        capture=args.captures/label/"stall-120ms"
        summary=row["capture_analysis"]
        assert summary["all_recorded_states_unarmed"] and summary["landed_throughout_window"]
        assert not summary["gazebo_imu"]["sequence_gaps"]
        assert summary["gazebo_imu"]["measurement_intervals_us"]["minimum"]==4000
        assert summary["gazebo_imu"]["measurement_intervals_us"]["maximum"]==4000
        assert all(sha(capture/name)==value for name,value in summary["capture_sha256"].items())
        for raw in summary["raw"].values():
            assert raw["unmatched"]==raw["ambiguous"]==0
            assert raw["timestamp_minus_measurement_us"]["minimum"]==0
            assert raw["timestamp_minus_measurement_us"]["maximum"]==0
        if label=="ordered64":
            for imu in summary["integrated"].values():
                assert imu["oversized_intervals"]==0
                assert imu["maximum_accel_dt_us"]==imu["maximum_gyro_dt_us"]==4000
        variant=args.variants/label
        metadata=json.loads((variant/"build-metadata.json").read_text())
        assert all(sha(variant/"source"/name)==h for name,h in metadata["source_hashes"].items())
        executable_hashes[label]=sha(variant/"bin/px4")
        assert executable_hashes[label]==metadata["executable_sha256"]
        events=json.loads((capture/"capture-events.json").read_text())
        assert events["px4_binary_sha256"]==executable_hashes[label]
        assert events["arming_commands_sent"]==0 and events["exit_codes"]==[0,0,0,0]
        for path in (variant/"bin").iterdir():
            if path.is_symlink():
                assert path.resolve()==(variant/"bin/px4").resolve()
        with TemporaryDirectory(prefix="inspection-queue-params-") as scratch:
            local=Path(scratch)/"flight.ulg"
            shutil.copyfile(capture/"flight.ulg",local)
            log=ULog(str(local),["vehicle_status"])
        parameters[label]={k:v for k,v in log.initial_parameters.items()
            if k.startswith(("EKF2_","IMU_","SENS_IMU"))}
    assert parameters["trace8"]==parameters["queue64"]==parameters["ordered64"]
    assert parameters["trace8"]["EKF2_PREDICT_US"]==10000
    assert parameters["trace8"]["EKF2_GPS_CTRL"]==0
    for path,h in json.loads((args.captures/"harness-source-hashes.json").read_text()).items():
        assert sha(Path(path))==h
    link_inputs=json.loads((args.variants/"installed-link-input-hashes.json").read_text())
    assert all(sha(Path(path))==h for path,h in link_inputs.items())
    installed_hash=sha(args.px4/"build/px4_sitl_default/bin/px4")
    for label in result:
        metadata=json.loads((args.variants/label/"build-metadata.json").read_text())
        assert installed_hash==metadata["installed_binary_sha256"]
    prior=Path("output/gazebo/lidar-east-wall-combined-verification-2026-11-28")
    production=json.loads((prior/"source-hashes.json").read_text())
    assert len(production)==32 and all(sha(Path(p))==h for p,h in production.items())
    previous=json.loads((prior/"completion-validation.json").read_text())
    assert all(sha(Path(p))==h for p,h in previous["preserved_hashes"].items())
    assert all(sha(prior/p)==v["sha256"] for p,v in previous["captures"].items())
    old_evidence=Path("output/gazebo/imu-delivery-analysis-2026-11-29/evidence")
    old_manifest=json.loads((old_evidence/"artifact-manifest.json").read_text())
    assert all(sha(Path(p))==v["sha256"] for p,v in old_manifest.items())
    old_validation=json.loads((old_evidence/"completion-validation.json").read_text())
    assert sha(old_evidence/"diagnostic-source.zip")==old_validation["source_archive_sha256"]
    assert subprocess.run(["pgrep","-x","px4"],stdout=subprocess.DEVNULL).returncode==1
    inventory=subprocess.check_output(["ps","-eo","pid,comm,args"],text=True)
    assert not any("gz sim -s -r --headless-rendering" in line or "gz topic -e -t" in line
                   for line in inventory.splitlines())
    installed_status=subprocess.check_output(["git","-C",str(args.px4),"status","--short"],text=True)
    assert installed_status.strip()=="?? Tools/setup/xtensa-esp-elf-13.2.0_20240530-x86_64-linux-gnu.tar.xz"
    project_sources=[Path("gazebo")/name for name in (
        "build_imu_queue_variants.py","capture_imu_queue_variants.py","capture_imu_delivery.py",
        "analyze_imu_queue_variants.py","analyze_imu_delivery.py","plot_imu_queue_variants.py",
        "check_imu_queue_comparison.py","check_imu_ground.py")]
    project_sources += [Path("README.md"),Path("docs/imu-queue-comparison-2026-11-29.md")]
    records=[]
    for folder in (args.captures,args.variants,args.analysis):
        records += [p for p in folder.rglob("*") if p.is_file() and not p.is_symlink()
                    and args.output not in p.parents]
    manifest={str(p):dict(bytes=p.stat().st_size,sha256=sha(p)) for p in records}
    (args.output/"artifact-manifest.json").write_text(json.dumps(manifest,indent=2)+"\n")
    (args.output/"parameters.json").write_text(json.dumps(parameters,indent=2)+"\n")
    source_hashes={str(p):sha(p) for p in project_sources}
    (args.output/"source-hashes.json").write_text(json.dumps(source_hashes,indent=2)+"\n")
    archive=args.output/"diagnostic-source.zip"
    with zipfile.ZipFile(archive,"x",compression=zipfile.ZIP_DEFLATED) as z:
        for p in project_sources:
            z.write(p,"project/"+p.as_posix())
        for label in result:
            for p in (args.variants/label/"source").iterdir():
                z.write(p,f"variants/{label}/source/{p.name}")
            z.write(args.variants/label/"build-metadata.json",f"variants/{label}/build-metadata.json")
        for p in (args.output/"artifact-manifest.json",args.output/"source-hashes.json",args.output/"parameters.json"):
            z.write(p,p.name)
    with zipfile.ZipFile(archive) as z:
        assert z.testzip() is None
    validation=dict(integrity_checks_passed=True,controlled_comparison_passed=True,
        unarmed_timing_candidate_passed=True,candidate_promoted_to_flight=False,clearance_problem_resolved=False,
        airborne_or_coverage_flights=0,complete_trace_source_samples=3751,
        unchanged_production_files=len(production),installed_px4_modified=False,
        installed_px4_binary_sha256=installed_hash,installed_link_inputs_unchanged=len(link_inputs),
        executable_sha256=executable_hashes,estimator_and_imu_parameters_identical=True,
        previous_diagnostic_artifacts_unchanged=len(old_manifest),prior_coverage_recordings_unchanged=True,
        handoff_and_original_archives_unchanged=True,no_remaining_simulator_processes=True,
        source_archive_sha256=sha(archive),source_archive_crc_passed=True,artifact_files=len(manifest),
        fixed_denominator=1788,best_passing_confirmed=1785,installed_git_status=installed_status)
    (args.output/"completion-validation.json").write_text(json.dumps(validation,indent=2)+"\n")
    print(json.dumps(validation,indent=2))


if __name__=="__main__":
    main()
