"""Preserve integrated unarmed clock-gate evidence, failures and production hashes."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import zipfile

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from gazebo.clock_confirmation_instrumentation import HELPER,EMIT


def sha(path):
    h=hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda:stream.read(1024*1024),b""): h.update(block)
    return h.hexdigest()


def read(path): return json.loads(path.read_text())


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--px4",type=Path,default=Path.home()/"PX4-Autopilot")
    args=parser.parse_args(); args.output.mkdir(parents=True,exist_ok=False)
    base=Path("output/gazebo")
    prior=base/"synced-odometry-evidence-2026-12-03"
    previous=read(prior/"completion-validation.json")
    expected={p:v["sha256"] for p,v in read(prior/"artifact-manifest.json").items()}
    expected[str(prior/"diagnostic-source.zip")]=previous["source_archive_sha256"]
    production=read(base/"lidar-east-wall-combined-verification-2026-11-28/source-hashes.json")
    assert len(production)==32; expected.update(production)
    expected["docs/handoff-prompt.md"]="b89acb6afd0c14a567a03c3880b76a5593bc31eeff947d8541ae509b52e13a4b"
    assert all(sha(Path(p))==h for p,h in expected.items())
    build=base/"native-clock-confirmation-build-2026-12-03"
    metadata=read(build/"build-metadata.json")
    old=read(base/"imu-live-supervisor-build-2026-12-01/build-metadata.json")
    assert metadata["build_returncode"]==metadata["configure_returncode"]==0
    assert sha(build/"bin/px4")==metadata["candidate_binary_sha256"]
    assert metadata["live_clock_confirmation"] and metadata["live_supervisor_transport"]
    assert all(metadata["changed_source_sha256"][p]==h for p,h in old["changed_source_sha256"].items())
    assert set(metadata["changed_source_sha256"])-set(old["changed_source_sha256"])=={"src/lib/timesync/Timesync.cpp"}
    assert all(sha(build/"source"/p)==h for p,h in metadata["changed_source_sha256"].items())
    candidate=(build/"source/src/lib/timesync/Timesync.cpp").read_text()
    assert candidate.replace('\n'+HELPER,'').replace(EMIT,'')==(args.px4/"src/lib/timesync/Timesync.cpp").read_text()
    assert sha(args.px4/"build/px4_sitl_default/bin/px4")==metadata["installed_binary_sha256"]=="33105dc78cc74a0a55a5d1752ff16b0eac7352cb2eb82561e4eee0bccbbd05c9"
    assert subprocess.run(["pgrep","-x","px4"],stdout=subprocess.DEVNULL).returncode==1
    process_list=subprocess.check_output(["ps","-eo","pid,comm,args"],text=True)
    assert not any("gz sim -s -r --headless-rendering" in line or "gz topic -e -t" in line for line in process_list.splitlines())
    cases={"clean":("native-clock-gate-clean-2026-12-03-v2","native-clock-gate-clean-analysis-2026-12-03-v3"),
        "confirmation_silence":("native-clock-gate-confirmation-silence-2026-12-03","native-clock-gate-confirmation-silence-analysis-2026-12-03"),
        "reader_restart":("native-clock-gate-reader-restart-2026-12-03","native-clock-gate-reader-restart-analysis-2026-12-03")}
    folders=[]; results={}; hashes=None; protocol=None
    for label,(capture_name,analysis_name) in cases.items():
        run=base/capture_name; analysis=base/analysis_name
        folders.extend((run,analysis))
        result=read(analysis/"qualification.json"); results[label]=result
        assert result["unarmed_command_gate_qualified"] and all(result["checks"].values())
        assert not result["airborne_qualified"] and not result["coverage_flight"]
        assert result["wire_pose_packets"]==result["matched_pose_packets"]
        assert result["maximum_abs_pose_conversion_error_us"]<=8000
        assert result["imu_audit"]["original_raw_and_integrated_checks_passed"]
        assert all(sha(Path(p))==h for p,h in result["source_hashes"].items())
        current=read(run/"source-hashes.json")
        assert all(sha(Path(p))==h==sha(run/"source-at-capture"/p) for p,h in current.items())
        if hashes is None: hashes=current
        else: assert hashes==current
        declared=read(run/"declared-protocol.json"); declared.pop("case")
        if protocol is None: protocol=declared
        else: assert protocol==declared
        capture=read(run/"capture/capture-events.json")
        assert capture["completed"] and capture["ground_only"] and capture["arming_commands_sent"]==0
        assert capture["px4_binary_sha256"]==metadata["candidate_binary_sha256"]
        assert capture["exit_codes"][0] in (0,-9) and capture["exit_codes"][1:]==[0]*3
    initial=base/"native-clock-gate-clean-2026-12-03"
    assert (initial/"failure.json").exists()
    assert read(initial/"capture/offboard-transport.json")["stop_request"]["reason"]=="invalid_native_clock_conversion"
    rejected=base/"native-clock-gate-clean-analysis-2026-12-03-v2"
    assert read(rejected/"qualification.json")["failed_checks"]==["clean_stays_open"] and (rejected/"validator-scope.json").exists()
    tests=base/"native-clock-gate-final-tests-2026-12-03/tests.log"
    assert "Ran 98 tests" in tests.read_text() and "\nOK\n" in tests.read_text()
    folders.extend((initial,rejected,tests.parent,base/"native-clock-gate-preflight-2026-12-03",
        base/"native-clock-gate-preflight-2026-12-03-v2",base/"native-clock-gate-preflight-2026-12-03-v3",build))
    manifest={str(p):dict(bytes=p.stat().st_size,sha256=sha(p)) for folder in folders for p in folder.rglob("*") if p.is_file() and not p.is_symlink()}
    (args.output/"artifact-manifest.json").write_text(json.dumps(manifest,indent=2)+"\n")
    sources=[Path("gazebo")/p for p in ("native_clock_gate.py","native_clock_transport.py","simulator_clock_sync.py",
        "supervised_offboard.py","capture_native_clock_gate.py","analyze_native_clock_gate.py",
        "clock_confirmation_instrumentation.py","build_isolated_imu_px4.py","check_native_clock_gate.py")]
    sources += [Path(p) for p in ("tests/test_native_clock_gate.py","tests/test_native_clock_transport.py",
        "tests/test_supervised_offboard.py","README.md","docs/project-direction.md","docs/native-clock-command-gate-2026-12-03.md")]
    archive=args.output/"diagnostic-source.zip"
    with zipfile.ZipFile(archive,"x",compression=zipfile.ZIP_DEFLATED) as z:
        for p in sources: z.write(p,"current-project/"+p.as_posix())
        for folder in folders:
            for p in folder.rglob("*"):
                if p.is_file() and not p.is_symlink() and p.suffix in (".py",".json",".patch"):
                    z.write(p,"diagnostics/"+p.relative_to(base).as_posix())
        for p in (build/"source").rglob("*"):
            if p.is_file(): z.write(p,"native-source/"+p.relative_to(build/"source").as_posix())
        for p in (tests,args.output/"artifact-manifest.json"): z.write(p,"evidence/"+p.name)
    with zipfile.ZipFile(archive) as z: assert z.testzip() is None
    final=dict(integrity_checks_passed=True,focused_tests_passed=98,unarmed_cases_qualified=list(results),
        matched_pose_packets={k:r["matched_pose_packets"] for k,r in results.items()},
        maximum_pose_time_error_us={k:r["maximum_abs_pose_conversion_error_us"] for k,r in results.items()},
        native_confirmation_required_live=True,native_timing_decisions_unchanged=True,
        queued_commands_and_route_entries_rechecked=True,initial_failure_and_validator_result_preserved=True,
        production_files_unchanged=32,handoff_prompt_unchanged=True,installed_px4_unchanged=True,
        candidate_binary_sha256=metadata["candidate_binary_sha256"],no_remaining_simulator_processes=True,
        prior_artifacts_rechecked=len(expected),new_artifacts=len(manifest),airborne_flights=0,hardware_flights=0,
        airborne_lifecycle_qualified=False,stopping_fix_qualified=False,native_process_restart_tested_live=False,
        candidate_promoted=False,coverage_denominator=1788,best_original_passing_confirmed=1785,
        source_archive_sha256=sha(archive),source_archive_crc_passed=True)
    (args.output/"completion-validation.json").write_text(json.dumps(final,indent=2)+"\n")
    print(json.dumps(final,indent=2))


if __name__=="__main__": main()
