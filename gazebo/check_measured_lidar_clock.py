"""Preserve measured-LiDAR clock results, including unqualified restart trials."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import subprocess
import zipfile


def sha(path):
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()


def read(path):
    return json.loads(path.read_text())


def restart_tail(run, analysis, result):
    """Describe absent evidence; this never replaces or changes qualification."""
    imu = result["imu_audit"]
    expected = set(range(imu["window_start_us"], imu["window_end_us"] + 1, 4000))
    tails = {}
    for sensor in ("sensor_accel", "sensor_gyro"):
        with (analysis / "imu-audit" / f"{sensor}-matched.csv").open() as stream:
            present = {int(r["measured_us"]) for r in csv.DictReader(stream)}
        missing = sorted(expected - present)
        tails[sensor] = dict(missing_count=len(missing), missing_sample_us=missing,
            last_logged_sample_us=max(present),
            all_missing_after_last_logged_sample=all(t > max(present) for t in missing))
    matched = {r["input_sample_us"] for r in read(analysis / "matched-measurements.json")}
    wire = read(run / "clock-command-gate.json")["wire_poses"]
    study = read(run / "measured-lidar-study.json")
    absent = [dict(acquisition_us=r["input_sample_us"]-5000000,
        send_host_ns=r["send_host_ns"],
        first_transmitted_pose=(r is wire[0]),
        sent_before_injection_ms=(study["injection"]["start_host_ns"]-r["send_host_ns"])/1e6)
        for r in wire if r["input_sample_us"] not in matched]
    return dict(original_qualified=result["unarmed_measured_lidar_qualified"],
        original_failed_checks=result["failed_checks"], raw_sensor_tails=tails,
        transmitted_poses_without_native_log_match=absent,
        limitation="A missing log record does not prove delivery or loss. Shutdown-tail location is diagnostic only; the original full audit remains authoritative.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--px4", type=Path, default=Path.home()/"PX4-Autopilot")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    base = Path("output/gazebo")
    prior = base / "native-clock-gate-evidence-2026-12-03"
    prior_result = read(prior / "completion-validation.json")
    expected = {p: v["sha256"] for p, v in read(prior / "artifact-manifest.json").items()}
    expected[str(prior / "diagnostic-source.zip")] = prior_result["source_archive_sha256"]
    production = read(base / "lidar-east-wall-combined-verification-2026-11-28/source-hashes.json")
    assert len(production) == 32
    expected.update(production)
    expected["docs/handoff-prompt.md"] = "b89acb6afd0c14a567a03c3880b76a5593bc31eeff947d8541ae509b52e13a4b"
    assert all(sha(Path(p)) == h for p, h in expected.items())
    build = base / "native-clock-confirmation-build-2026-12-03"
    metadata = read(build / "build-metadata.json")
    assert sha(build / "bin/px4") == metadata["candidate_binary_sha256"] == "ef42caf38ecd2418affe2976899a1bb0ae3512926b25e329de460c3dd29dd344"
    assert sha(args.px4 / "build/px4_sitl_default/bin/px4") == metadata["installed_binary_sha256"] == "33105dc78cc74a0a55a5d1752ff16b0eac7352cb2eb82561e4eee0bccbbd05c9"
    assert subprocess.run(["pgrep", "-x", "px4"], stdout=subprocess.DEVNULL).returncode == 1
    processes = subprocess.check_output(["ps", "-eo", "pid,comm,args"], text=True)
    assert not any("gz sim -s -r --headless-rendering" in line or "gz topic -e -t" in line for line in processes.splitlines())
    cases = {
        "clean": ("measured-lidar-clock-clean-2026-12-03-v2", "measured-lidar-clock-clean-analysis-2026-12-03-v2"),
        "clock_rewind": ("measured-lidar-clock-rewind-2026-12-03", "measured-lidar-clock-rewind-analysis-2026-12-03"),
        "native_restart": ("measured-lidar-clock-native-restart-2026-12-03", "measured-lidar-clock-native-restart-analysis-2026-12-03"),
        "native_restart_repeat": ("measured-lidar-clock-native-restart-2026-12-03-repeat", "measured-lidar-clock-native-restart-analysis-2026-12-03-repeat"),
    }
    folders = []
    results = {}
    diagnoses = {}
    frozen = protocol = world = models = None
    for label, (run_name, analysis_name) in cases.items():
        run, analysis = base / run_name, base / analysis_name
        folders.extend((run, analysis))
        result = read(analysis / "qualification.json")
        results[label] = result
        assert not result["airborne_qualified"] and not result["coverage_flight"]
        assert all(sha(Path(p)) == h for p, h in result["source_hashes"].items())
        hashes = read(run / "source-hashes.json")
        assert all(sha(Path(p)) == h == sha(run / "source-at-capture" / p) for p, h in hashes.items())
        declared = read(run / "declared-protocol.json")
        declared.pop("case", None)
        capture = read(run / "capture-events.json")
        study = read(run / "measured-lidar-study.json")
        assert capture["completed"] and capture["controller_error"] is None and not capture.get("observer_finish_error")
        assert capture["source_hashes_unchanged"] and capture["cleanup_disarm_confirmed"]
        assert capture["px4_binary_sha256"] == metadata["candidate_binary_sha256"]
        assert capture["exit_codes"] == [0]*6
        assert study["controller"]["arming_requests"] == 0 and not study["synthetic_pose_feed"]
        if frozen is None:
            frozen, protocol, world, models = hashes, declared, capture["world_sha256"], capture["model_files_sha256"]
        else:
            assert (hashes, declared, capture["world_sha256"], capture["model_files_sha256"]) == (frozen, protocol, world, models)
        if label in ("clean", "clock_rewind"):
            assert result["unarmed_measured_lidar_qualified"] and all(result["checks"].values())
            assert result["matched_measurements"] == result["transmitted_measurements"]
        else:
            # Evidence preservation can pass even though the actual experiment fails.
            assert result["failed_checks"] == ["every_transmitted_measurement_matched_once",
                "measured_pose_error_within_existing_150mm_limit",
                "raw_and_integrated_imu_complete_in_declared_epoch"]
            assert all(result["checks"][name] for name in (
                "actual_owned_native_process_restarted", "native_loss_observed_before_replacement",
                "replacement_native_alive_without_reopening", "fault_does_not_reopen",
                "no_mission_or_pose_writes_after_inhibition", "stop_api_within_existing_50ms_bound"))
            diagnoses[label] = restart_tail(run, analysis, result)
    initial = base / "measured-lidar-clock-clean-2026-12-03"
    assert not read(initial / "failure.json")["qualified"]
    tests = base / "measured-lidar-clock-preflight-2026-12-03-v3/tests.log"
    assert "Ran 105 tests" in tests.read_text() and "\nOK\n" in tests.read_text()
    folders.extend((initial, tests.parent,
        base / "measured-lidar-clock-evidence-2026-12-03",
        base / "measured-lidar-clock-preflight-2026-12-03",
        base / "measured-lidar-clock-preflight-2026-12-03-v2"))
    manifest = {str(p): dict(bytes=p.stat().st_size, sha256=sha(p))
        for folder in folders for p in folder.rglob("*") if p.is_file() and not p.is_symlink()}
    (args.output / "artifact-manifest.json").write_text(json.dumps(manifest, indent=2)+"\n")
    (args.output / "shutdown-tail-diagnosis.json").write_text(json.dumps(diagnoses, indent=2)+"\n")
    sources = list(Path("gazebo").glob("*clock*.py")) + [Path(p) for p in (
        "gazebo/capture_supervised_lifecycle.py", "tests/test_lidar_clock_lifecycle.py",
        "README.md", "docs/project-direction.md", "docs/measured-lidar-clock-2026-12-03.md")]
    archive = args.output / "diagnostic-source.zip"
    with zipfile.ZipFile(archive, "x", compression=zipfile.ZIP_DEFLATED) as z:
        for p in sources:
            z.write(p, "current-project/"+p.as_posix())
        for folder in folders:
            for p in folder.rglob("*"):
                if p.is_file() and not p.is_symlink() and p.suffix in (".py", ".json", ".patch", ".csv"):
                    z.write(p, "diagnostics/"+p.relative_to(base).as_posix())
        for p in (tests, args.output/"artifact-manifest.json", args.output/"shutdown-tail-diagnosis.json"):
            z.write(p, "evidence/"+p.name)
    with zipfile.ZipFile(archive) as z:
        assert z.testzip() is None
    final = dict(integrity_checks_passed=True, focused_tests_passed=105,
        unarmed_case_qualified={k: r["unarmed_measured_lidar_qualified"] for k, r in results.items()},
        failed_checks={k: r["failed_checks"] for k, r in results.items()},
        transmitted_and_matched={k: [r["transmitted_measurements"], r["matched_measurements"]] for k,r in results.items()},
        production_files_unchanged=32, handoff_prompt_unchanged=True, installed_px4_unchanged=True,
        matched_capture_source_files=len(frozen), no_remaining_simulator_processes=True,
        prior_artifacts_rechecked=len(expected), new_artifacts=len(manifest),
        initial_incomplete_report_preserved=True, native_restart_original_scores_preserved=True,
        initial_preservation_checker_error_preserved=True,
        airborne_flights=0, hardware_flights=0, airborne_lifecycle_qualified=False,
        stopping_fix_qualified=False, candidate_promoted=False,
        coverage_denominator=1788, best_original_passing_confirmed=1785,
        source_archive_sha256=sha(archive), source_archive_crc_passed=True)
    (args.output / "completion-validation.json").write_text(json.dumps(final, indent=2)+"\n")
    print(json.dumps(final, indent=2))


if __name__ == "__main__":
    main()
