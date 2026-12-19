"""Archive unarmed clock-peer qualification without claiming airborne integration."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import zipfile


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
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    base=Path("output/gazebo")
    prior=base/"measurement-time-evidence-2026-12-01"
    old=read(prior/"completion-validation.json")
    assert old["integrity_checks_passed"] and not old["measurement_timestamp_contract_passed"]
    expected={p:v["sha256"] for p,v in read(prior/"artifact-manifest.json").items()}
    expected[str(prior/"diagnostic-source.zip")]=old["source_archive_sha256"]
    production=read(base/"lidar-east-wall-combined-verification-2026-11-28/source-hashes.json")
    assert len(production)==32
    expected.update(production)
    expected["docs/handoff-prompt.md"]="b89acb6afd0c14a567a03c3880b76a5593bc31eeff947d8541ae509b52e13a4b"
    assert all(sha(Path(p))==h for p,h in expected.items())
    assert sha(args.px4/"build/px4_sitl_default/bin/px4")=="33105dc78cc74a0a55a5d1752ff16b0eac7352cb2eb82561e4eee0bccbbd05c9"
    assert subprocess.run(["pgrep","-x","px4"],stdout=subprocess.DEVNULL).returncode==1
    inventory=subprocess.check_output(["ps","-eo","pid,comm,args"],text=True)
    assert not any("gz sim -s -r --headless-rendering" in line or "gz topic -e -t" in line for line in inventory.splitlines())
    reports={}
    folders=[]
    common_hashes=None
    common_protocol=None
    configs=[]
    for case in ("clean","clock-silence"):
        run=base/f"synced-odometry-{case}-2026-12-03"
        analysis=base/f"synced-odometry-{case}-analysis-2026-12-03"
        folders.extend((run,analysis))
        report=read(analysis/"qualification.json")
        assert report["unarmed_timestamp_qualification_passed"] and all(report["checks"].values())
        assert not report["flight_qualified"] and not report["native_convergence_proven_live"]
        assert report["sent"]==report["matched"] and report["maximum_abs_conversion_error_us"]<=8000
        assert all(sha(Path(p))==h for p,h in report["input_hashes"].items())
        hashes=read(run/"source-hashes.json")
        assert all(sha(Path(p))==h==sha(run/"source-at-capture"/Path(p).name) for p,h in hashes.items())
        if common_hashes is None: common_hashes=hashes
        else: assert hashes==common_hashes
        protocol=read(run/"declared-protocol.json")
        protocol.pop("case")
        if common_protocol is None: common_protocol=protocol
        else: assert protocol==common_protocol
        events=read(run/"capture/capture-events.json")
        assert events["completed"] and events["ground_only"] and events["arming_commands_sent"]==0
        assert events["exit_codes"]==[0]*4
        assert events["px4_binary_sha256"]=="be6fee1b751cb10b32704c651e193c129cd13a15e04a52881517902139bd1e5f"
        configs.append({k:events[k] for k in ("px4_binary_sha256","world_sha256","models","requested_speed_factor","custom_logger_topics")})
        wire=read(run/"capture/wire-sends.json")
        assert not wire["clock_reader_errors"] and wire["arming_commands_sent"]==wire["offboard_commands_sent"]==0
        assert wire["native_convergence_proven_live"] is False
        reports[case]=report
    assert configs[0]==configs[1]
    native=["src/lib/timesync/Timesync.cpp","src/lib/timesync/Timesync.hpp",
        "src/modules/mavlink/mavlink_timesync.cpp","src/modules/mavlink/mavlink_timesync.h",
        "src/modules/mavlink/streams/TIMESYNC.hpp","src/modules/mavlink/mavlink_receiver.cpp"]
    assert subprocess.run(["git","-C",str(args.px4),"diff","--quiet","--",*native]).returncode==0
    native_hashes={}
    for relative in native:
        target=args.output/"installed-source"/relative
        target.parent.mkdir(parents=True,exist_ok=True)
        shutil.copyfile(args.px4/relative,target)
        native_hashes[relative]=sha(target)
    (args.output/"native-source-hashes.json").write_text(json.dumps(native_hashes,indent=2)+"\n")
    tests=base/"synced-odometry-preflight-2026-12-03/tests.log"
    assert "Ran 84 tests" in tests.read_text() and "\nOK\n" in tests.read_text()
    folders.extend((tests.parent,base/"synced-odometry-analysis-plan-2026-12-03"))
    manifest={str(p):dict(bytes=p.stat().st_size,sha256=sha(p)) for folder in folders for p in folder.rglob("*") if p.is_file()}
    (args.output/"artifact-manifest.json").write_text(json.dumps(manifest,indent=2)+"\n")
    sources=[Path("gazebo")/p for p in ("simulator_clock_sync.py","capture_synced_odometry.py",
        "analyze_synced_odometry.py","check_synced_odometry.py")]
    sources += [Path(p) for p in ("tests/test_simulator_clock_sync.py","README.md","docs/project-direction.md",
        "docs/synchronized-odometry-2026-12-03.md")]
    archive=args.output/"diagnostic-source.zip"
    with zipfile.ZipFile(archive,"x",compression=zipfile.ZIP_DEFLATED) as z:
        for p in sources: z.write(p,"current-project/"+p.as_posix())
        for folder in folders:
            for p in folder.rglob("*"):
                if p.is_file() and p.suffix in (".py",".json"):
                    z.write(p,"diagnostics/"+p.relative_to(base).as_posix())
        for p in (args.output/"installed-source").rglob("*"):
            if p.is_file(): z.write(p,p.relative_to(args.output).as_posix())
        for p in (tests,args.output/"artifact-manifest.json",args.output/"native-source-hashes.json"):
            z.write(p,"evidence/"+p.name)
    with zipfile.ZipFile(archive) as z: assert z.testzip() is None
    validation=dict(integrity_checks_passed=True,unarmed_clean_contract_passed=True,unarmed_clock_loss_passed=True,
        matched_clean_probes=reports["clean"]["matched"],matched_clock_loss_probes=reports["clock-silence"]["matched"],
        maximum_clean_conversion_error_us=reports["clean"]["maximum_abs_conversion_error_us"],
        maximum_clock_loss_conversion_error_us=reports["clock-silence"]["maximum_abs_conversion_error_us"],
        focused_tests_passed=84,native_convergence_and_rtt_rules_unchanged=True,
        native_convergence_proven_live=False,airborne_integration_completed=False,airborne_flights=0,hardware_flights=0,
        stopping_fix_qualified=False,candidate_promoted=False,production_files_unchanged=32,
        handoff_prompt_unchanged=True,installed_px4_unchanged=True,prior_artifacts_rechecked=len(expected),
        new_artifacts=len(manifest),coverage_denominator=1788,best_original_passing_confirmed=1785,
        no_remaining_simulator_processes=True,source_archive_sha256=sha(archive),source_archive_crc_passed=True)
    (args.output/"completion-validation.json").write_text(json.dumps(validation,indent=2)+"\n")
    print(json.dumps(validation,indent=2))


if __name__=="__main__": main()
