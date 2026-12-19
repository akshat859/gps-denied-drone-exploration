"""Preserve this diagnostic's sources and verify the unchanged flight baseline."""
import argparse
import hashlib
import json
import shutil
import subprocess
import zipfile
from pathlib import Path


def digest(path):
    result = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024*1024), b""):
            result.update(block)
    return result.hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--px4", type=Path, default=Path.home()/"PX4-Autopilot")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    prior = Path("output/gazebo/lidar-east-wall-combined-verification-2026-11-28")
    validation = json.loads((prior/"completion-validation.json").read_text())
    production = json.loads((prior/"source-hashes.json").read_text())
    assert len(production) == 32
    assert all(digest(Path(p)) == h for p,h in production.items())
    assert all(digest(Path(p)) == h for p,h in validation["preserved_hashes"].items())
    assert digest(prior/"production-source.zip") == validation["production_archive_sha256"]
    with zipfile.ZipFile(prior/"production-source.zip") as z:
        assert z.testzip() is None
    assert all(digest(prior/p) == record["sha256"] for p,record in validation["captures"].items())
    probe = Path("output/gazebo/native-imu-probe-2026-11-29")
    build = probe/"build-v5"
    metadata = json.loads((build/"build-metadata.json").read_text())
    assert digest(Path("gazebo/native_imu_timing_probe.cpp")) == metadata["probe_source_sha256"]
    assert digest(build/"native-imu-probe") == metadata["executable_sha256"]
    assert all(digest(Path(p)) == h for p,h in metadata["libraries"].items())
    assert not (build/"probe-source.cpp").exists()
    shutil.copyfile("gazebo/native_imu_timing_probe.cpp", build/"probe-source.cpp")
    results = json.loads((probe/"results-v2/summary.json").read_text())
    assert results["passed"] and results["cases"] == 30
    assert results["binary_sha256"] == metadata["executable_sha256"]
    commit = subprocess.check_output(["git", "-C", str(args.px4), "rev-parse", "HEAD"], text=True).strip()
    assert commit == metadata["px4_commit"]
    installed_status = subprocess.check_output(["git", "-C", str(args.px4), "status", "--short"], text=True)
    assert installed_status.strip() == "?? Tools/setup/xtensa-esp-elf-13.2.0_20240530-x86_64-linux-gnu.tar.xz"
    assert subprocess.run(["pgrep", "-x", "px4"], stdout=subprocess.DEVNULL).returncode == 1
    inventory = subprocess.check_output(["ps", "-eo", "pid,comm,args"], text=True)
    assert not any("gz sim -s -r --headless-rendering" in line or "gz topic -e -t" in line
                   for line in inventory.splitlines())
    local_files = [Path(p) for p in (
        "gazebo/native_imu_timing_probe.cpp", "gazebo/build_native_imu_probe.py",
        "gazebo/check_native_imu_probe.py", "gazebo/capture_imu_delivery.py",
        "gazebo/analyze_imu_delivery.py", "gazebo/plot_imu_delivery.py",
        "gazebo/archive_imu_delivery.py", "gazebo/check_imu_ground.py",
        "docs/imu-delivery-2026-11-29.md", "README.md")]
    installed_files = [Path(p) for p in (
        "src/modules/simulation/gz_bridge/GZBridge.cpp",
        "src/modules/sensors/vehicle_imu/VehicleIMU.cpp",
        "src/modules/sensors/vehicle_imu/VehicleIMU.hpp",
        "src/modules/ekf2/EKF/estimator_interface.cpp",
        "src/modules/ekf2/EKF/estimator_interface.h",
        "src/modules/ekf2/EKF/imu_down_sampler/imu_down_sampler.cpp",
        "src/modules/ekf2/EKF/imu_down_sampler/imu_down_sampler.hpp",
        "src/modules/logger/logger.cpp", "src/modules/logger/logged_topics.cpp",
        "msg/SensorAccel.msg", "msg/SensorGyro.msg")]
    source_manifest = {str(p): digest(p) for p in local_files}
    installed_manifest = {str(p): digest(args.px4/p) for p in installed_files}
    recorded_files = []
    for folder in (Path("output/gazebo/imu-delivery-2026-11-29"),
                   Path("output/gazebo/imu-delivery-analysis-2026-11-29"),
                   build, probe/"results-v2"):
        recorded_files.extend(p for p in folder.rglob("*") if p.is_file()
                              and args.output not in p.parents)
    artifact_manifest = {str(p): dict(bytes=p.stat().st_size, sha256=digest(p)) for p in recorded_files}
    (args.output/"artifact-manifest.json").write_text(json.dumps(artifact_manifest, indent=2)+"\n")
    (args.output/"source-hashes.json").write_text(json.dumps(source_manifest, indent=2)+"\n")
    (args.output/"installed-source-hashes.json").write_text(json.dumps(installed_manifest, indent=2)+"\n")
    archive = args.output/"diagnostic-source.zip"
    with zipfile.ZipFile(archive, "x", compression=zipfile.ZIP_DEFLATED) as z:
        for p in local_files:
            z.write(p, "project/"+p.as_posix())
        for p in installed_files:
            z.write(args.px4/p, "installed-px4/"+p.as_posix())
        for p in (build/"build-command.json", build/"build-metadata.json", build/"probe-source.cpp",
                  probe/"results-v2/summary.json"):
            z.write(p, p.as_posix())
        for p in (args.output/"artifact-manifest.json", args.output/"source-hashes.json",
                  args.output/"installed-source-hashes.json"):
            z.write(p, p.name)
    with zipfile.ZipFile(archive) as z:
        assert z.testzip() is None
    result = dict(integrity_checks_passed=True, unarmed_diagnostic_only=True,
        airborne_or_coverage_flights=0, coverage_record_unchanged=True,
        installed_px4_modified=False, px4_commit=commit, installed_git_status=installed_status,
        production_files_unchanged=len(production), prior_recording_hashes_unchanged=True,
        preserved_archive_and_handoff_hashes=validation["preserved_hashes"],
        native_checks_passed=30, native_binary_sha256=metadata["executable_sha256"],
        source_archive_sha256=digest(archive), source_archive_crc_passed=True,
        artifact_files=len(artifact_manifest), no_remaining_simulator_processes=True,
        clearance_problem_resolved=False, ordered_delivery_candidate_promoted=False,
        process_inventory=inventory)
    (args.output/"completion-validation.json").write_text(json.dumps(result, indent=2)+"\n")
    print(json.dumps({k:v for k,v in result.items() if k != "process_inventory"}, indent=2))


if __name__ == "__main__":
    main()
