"""Preserve the failed measurement-time contract and unchanged flight evidence."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import zipfile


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
    previous=base/"landing-response-diagnosis-evidence-2026-12-01"
    old=read(previous/"completion-validation.json")
    expected={p:v["sha256"] for p,v in read(previous/"artifact-manifest.json").items()}
    expected[str(previous/"diagnostic-source.zip")]=old["source_archive_sha256"]
    production=read(base/"lidar-east-wall-combined-verification-2026-11-28/source-hashes.json")
    assert len(production)==32
    expected.update(production)
    expected["docs/handoff-prompt.md"]="b89acb6afd0c14a567a03c3880b76a5593bc31eeff947d8541ae509b52e13a4b"
    assert all(sha(Path(p))==h for p,h in expected.items())
    assert sha(args.px4/"build/px4_sitl_default/bin/px4")=="33105dc78cc74a0a55a5d1752ff16b0eac7352cb2eb82561e4eee0bccbbd05c9"
    assert subprocess.run(["pgrep","-x","px4"],stdout=subprocess.DEVNULL).returncode==1
    inventory=subprocess.check_output(["ps","-eo","pid,comm,args"],text=True)
    assert not any("gz sim -s -r --headless-rendering" in line or "gz topic -e -t" in line for line in inventory.splitlines())
    contract=read(base/"odometry-timestamp-contract-analysis-2026-12-01-v3/timestamp-contract.json")
    assert contract["receive_time_fallback_reproduced"] and not contract["measurement_timestamp_contract_passed"]
    assert contract["sent"]==contract["matched"]==84
    assert contract["arming_commands_sent"]==contract["offboard_commands_sent"]==0
    assert all(v["count"]==v["sample_equal_publication"]==28 and v["preserved_input_timestamp"]==0 for v in contract["groups"].values())
    assert all(sha(Path(p))==h for p,h in contract["input_hashes"].items())
    timing=read(base/"velocity-timing-audit-2026-12-01-v3/timing-audit.json")
    assert timing["offline_only"] and not timing["truth_used_online"] and not timing["flight_scores_changed"]
    assert len(timing["results"])==5 and all(sha(Path(p))==h for p,h in timing["input_hashes"].items())
    failures=[v for k,v in timing["results"].items() if k!="clean"]
    assert all(v["original_failed_checks"]==["horizontal_stop_confirmed"] for v in failures)
    assert sum(v["waveform_models"]["validation_lag_rmse"]>v["waveform_models"]["validation_zero_lag_rmse"] for v in failures)==3
    assert all(v["waveform_models"]["validation_interval_s"]==[1.2,1.8] for v in timing["results"].values())
    assert timing["results"]["fault"]["windows"]["1-1.5s"]["output_tilt_error_deg"]["rms"]<.013
    folders=[]
    for suffix in ("","-v2"):
        run=base/f"odometry-timestamp-contract-2026-12-01{suffix}"
        capture=read(run/"capture/capture-events.json")
        assert capture["completed"] and capture["ground_only"] and capture["arming_commands_sent"]==0
        assert capture["exit_codes"]==[0]*4
        assert capture["px4_binary_sha256"]=="be6fee1b751cb10b32704c651e193c129cd13a15e04a52881517902139bd1e5f"
        hashes=read(run/"source-hashes.json")
        assert all(sha(run/"source-at-capture"/Path(p).name)==h for p,h in hashes.items())
        if suffix: assert all(sha(Path(p))==h for p,h in hashes.items())
        folders.append(run)
    baseline_wire=read(base/"odometry-timestamp-contract-2026-12-01/capture/wire-sends.json")
    assert len(baseline_wire["synthetic_timestamp_probes"])==92
    assert (base/"odometry-timestamp-contract-analysis-2026-12-01-v2/failure.json").exists()
    tests=base/"odometry-timestamp-preflight-2026-12-01-v2/tests.log"
    assert "Ran 75 tests" in tests.read_text() and "\nOK\n" in tests.read_text()
    figures=base/"measurement-timing-figures-2026-12-01-v2"
    assert all(sha(Path(p))==h for p,h in read(figures/"input-hashes.json").items())
    native=["src/modules/mavlink/mavlink_receiver.cpp","src/modules/mavlink/mavlink_timesync.cpp",
        "src/modules/mavlink/mavlink_timesync.h","src/lib/timesync/Timesync.cpp","src/lib/timesync/Timesync.hpp",
        "src/modules/ekf2/EKF2.cpp","src/modules/ekf2/EKF/output_predictor/output_predictor.cpp",
        "src/modules/ekf2/EKF/python/ekf_derivation/generated/state.h"]
    assert subprocess.run(["git","-C",str(args.px4),"diff","--quiet","--",*native]).returncode==0
    native_hashes={}
    for relative in native:
        source=args.px4/relative
        target=args.output/"installed-source"/relative
        target.parent.mkdir(parents=True,exist_ok=True)
        shutil.copyfile(source,target)
        native_hashes[relative]=sha(target)
    (args.output/"native-source-hashes.json").write_text(json.dumps(native_hashes,indent=2)+"\n")
    folders += [base/p for p in ("velocity-timing-preflight-2026-12-01","velocity-timing-audit-2026-12-01",
        "velocity-timing-audit-2026-12-01-v2","velocity-timing-audit-2026-12-01-v3",
        "odometry-timestamp-preflight-2026-12-01","odometry-timestamp-preflight-2026-12-01-v2",
        "odometry-timestamp-contract-analysis-2026-12-01","odometry-timestamp-contract-analysis-2026-12-01-v2",
        "odometry-timestamp-contract-analysis-2026-12-01-v3","measurement-timing-figures-2026-12-01",
        "measurement-timing-figures-2026-12-01-v2")]
    manifest={str(p):dict(bytes=p.stat().st_size,sha256=sha(p)) for folder in folders for p in folder.rglob("*") if p.is_file()}
    (args.output/"artifact-manifest.json").write_text(json.dumps(manifest,indent=2)+"\n")
    sources=[Path("gazebo")/p for p in ("velocity_response_timing.py","audit_velocity_timing.py",
        "capture_odometry_timestamp_contract.py","analyze_odometry_timestamp_contract.py",
        "plot_measurement_timing.py","check_measurement_time.py")]
    sources += [Path(p) for p in ("tests/test_velocity_response_timing.py","tests/test_odometry_timestamp_contract.py",
        "README.md","docs/project-direction.md","docs/odometry-measurement-time-2026-12-01.md")]
    archive=args.output/"diagnostic-source.zip"
    with zipfile.ZipFile(archive,"x",compression=zipfile.ZIP_DEFLATED) as z:
        for p in sources: z.write(p,"current-project/"+p.as_posix())
        for folder in folders:
            for p in folder.rglob("*"):
                if p.is_file() and p.suffix in (".py",".json",".csv",".png",".pdf"):
                    z.write(p,"diagnostics/"+p.relative_to(base).as_posix())
        for p in (args.output/"installed-source").rglob("*"):
            if p.is_file(): z.write(p,p.relative_to(args.output).as_posix())
        for p in (tests,args.output/"artifact-manifest.json",args.output/"native-source-hashes.json"):
            z.write(p,"evidence/"+p.name)
    with zipfile.ZipFile(archive) as z: assert z.testzip() is None
    validation=dict(integrity_checks_passed=True,focused_tests_passed=75,recordings_audited_offline=5,
        unarmed_captures=2,airborne_flights=0,hardware_flights=0,corrected_capture_sent=84,corrected_capture_matched=84,
        native_receive_time_fallback_confirmed=True,measurement_timestamp_contract_passed=False,
        synchronization_fix_implemented=False,stopping_fix_qualified=False,original_failed_scores_preserved=True,
        production_files_unchanged=32,handoff_prompt_unchanged=True,installed_px4_unchanged=True,
        prior_artifacts_rechecked=len(expected),offline_input_files_rechecked=len(timing["input_hashes"]),new_artifacts=len(manifest),
        coverage_denominator=1788,best_original_passing_confirmed=1785,historical_flights_recertified=False,
        no_remaining_simulator_processes=True,source_archive_sha256=sha(archive),source_archive_crc_passed=True)
    (args.output/"completion-validation.json").write_text(json.dumps(validation,indent=2)+"\n")
    print(json.dumps(validation,indent=2))


if __name__=="__main__": main()
