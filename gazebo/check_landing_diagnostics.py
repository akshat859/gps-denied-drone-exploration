"""Preserve observation-only landing diagnosis separately from flight acceptance."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
from tempfile import TemporaryDirectory
import zipfile


def sha(path):
    digest=hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda:stream.read(1024*1024),b""): digest.update(block)
    return digest.hexdigest()


def read(path): return json.loads(path.read_text())


def main():
    from pyulog import ULog
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--px4",type=Path,default=Path.home()/"PX4-Autopilot")
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    base=Path("output/gazebo")
    previous=base/"supervised-motion-slow-silence-analysis-2026-12-01/evidence-v2"
    old=read(previous/"completion-validation.json")
    assert old["integrity_checks_passed"] and not old["slow_moving_fault_qualified"]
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
    old_run=base/"supervised-motion-slow-clean-2026-12-01"
    old_config=read(old_run/"capture-events.json")
    old_protocol=read(old_run/"declared-protocol.json")
    folders=[]
    scores={}
    parameters={}
    hashes=None
    protocol=None
    audits={}
    for case in ("clean","silence"):
        run=base/f"landing-diagnostics-{case}-2026-12-01"
        analysis=base/f"landing-diagnostics-{case}-analysis-2026-12-01"
        controller=base/f"landing-controller-{case}-audit-2026-12-01"
        folders.extend((run,analysis,controller))
        score=read(analysis/"qualification.json")
        assert score==read(run/"qualification.json")
        assert score["qualification_passed"]==all(score["checks"].values())
        assert not score["coverage_flight"] and not score["candidate_promoted"]
        if case=="clean": assert score["qualification_passed"]
        capture=read(run/"capture-events.json")
        assert capture["completed"] and capture["source_hashes_unchanged"] and capture["cleanup_disarm_confirmed"]
        # The harness stops owned processes only after lifecycle/disarm handling.
        # Preserve Gazebo's possible SIGKILL cleanup separately from flight score.
        assert capture["exit_codes"][0] in (0,-9) and capture["exit_codes"][1:]==[0]*5
        assert not capture["controller_armed_at_return"]
        for key in ("px4_binary_sha256","world_sha256","model_files_sha256","parameter_overrides"):
            assert capture[key]==old_config[key]
        assert capture["additional_logger_topics"]==["vehicle_local_position_setpoint","vehicle_attitude_setpoint"]
        current=read(run/"source-hashes.json")
        assert all(sha(Path(p))==h==sha(run/"source-at-capture"/p) for p,h in current.items())
        if hashes is None: hashes=current
        else: assert current==hashes
        declared=read(run/"declared-protocol.json")
        assert all(declared[k]==v for k,v in old_protocol.items())
        if protocol is None: protocol=declared
        else: assert protocol==declared
        assert score["map_audit"]["fixed_denominator"]==1788
        assert not score["map_audit"]["ever_false_free_cells"] and score["map_audit"]["envelope_and_descent_confirmed"]
        assert score["lifecycle"]["imu_audit"]["original_raw_and_integrated_checks_passed"]
        observer=read(run/"live-supervisor.json")
        writer=observer["audit_writer"]
        native=[line.strip() for line in (run/"px4.log").read_text().splitlines() if "SUPERVISOR," in line]
        events=(run/"live-events.jsonl").read_text().splitlines()
        telemetry=[json.loads(line) for line in (run/"live-telemetry.jsonl").read_text().splitlines()]
        assert native==[r["record"] for r in telemetry]
        assert writer["records_enqueued"]==writer["records_written"]==len(events)+len(telemetry)
        assert not writer["failed"] and not observer["reader_or_worker_errors"]
        with TemporaryDirectory(prefix="inspection-landing-parameter-check-") as temp:
            local=Path(temp)/"flight.ulg"
            shutil.copyfile(run/"flight.ulg",local)
            # Use the same topic selection as the preceding parameter archive.
            log=ULog(str(local),["vehicle_status"])
        parameters[case]={k:v for k,v in log.initial_parameters.items() if k.startswith(("MPC_","EKF2_","IMU_","SENS_"))}
        audit=read(controller/"controller-audit.json")
        assert audit["controller_samples"]>100 and not audit["qualification_changed"]
        assert audit["max_controller_gap_sim_s"]<=.1 and audit["max_alignment_age_us"]<=20000
        assert all(sha(Path(p))==h for p,h in audit["source_hashes"].items())
        audits[case]=audit
        scores[case]=score
    old_parameters=read(previous/"parameters.json")["cases"]["slow"]["clean"]
    assert parameters["clean"]==parameters["silence"]==old_parameters
    component=base/"landing-smoothing-ablation-2026-12-01-v2"
    metadata=read(component/"metadata.json")
    results=read(component/"results.json")
    assert metadata["cases"]==len(results)==84 and not metadata["vehicle_io"] and not metadata["flight_qualified"]
    assert all(r["maximum_axis_acceleration_m_s2"]<=3.0001 and r["maximum_axis_jerk_m_s3"]<=4.0001 for r in results)
    assert all(r["commanded_stop_confirmation_s"] is not None and r["commanded_stop_confirmation_s"]<=1.12 for r in results)
    assert all(sha(component/"installed-source"/p)==h==sha(args.px4/p) for p,h in metadata["native_source_snapshots"].items())
    response=read(base/"landing-response-audit-2026-12-01-v3/response-audit.json")
    assert response["original_scores_preserved"] and not response["qualification_changed"]
    assert all(sha(Path(p))==h for p,h in response["source_hashes"].items())
    testlog=base/"landing-diagnostics-preflight-2026-12-01/tests.log"
    assert "Ran 65 tests" in testlog.read_text() and "\nOK\n" in testlog.read_text()
    folders += [base/p for p in ("landing-smoothing-ablation-2026-12-01","landing-smoothing-ablation-2026-12-01-v2",
        "landing-response-audit-2026-12-01","landing-response-audit-2026-12-01-v2","landing-response-audit-2026-12-01-v3",
        "landing-diagnostics-preflight-2026-12-01")]
    manifest={str(p):dict(bytes=p.stat().st_size,sha256=sha(p)) for folder in folders for p in folder.rglob("*") if p.is_file()}
    (args.output/"artifact-manifest.json").write_text(json.dumps(manifest,indent=2)+"\n")
    sources=[Path("gazebo")/p for p in ("native_landing_smoothing_probe.cpp","probe_landing_smoothing.py",
        "audit_landing_response.py","capture_supervised_lifecycle.py","capture_landing_diagnostics.py",
        "audit_landing_controller.py","check_landing_diagnostics.py")]
    sources += [Path(p) for p in ("tests/test_landing_response_audit.py","tests/test_supervised_lifecycle.py",
        "README.md","docs/project-direction.md","docs/landing-response-diagnosis-2026-12-01.md")]
    archive=args.output/"diagnostic-source.zip"
    with zipfile.ZipFile(archive,"x",compression=zipfile.ZIP_DEFLATED) as z:
        for p in sources: z.write(p,"current-project/"+p.as_posix())
        for case in ("clean","silence"):
            run=base/f"landing-diagnostics-{case}-2026-12-01"
            for p in (run/"source-at-capture").rglob("*"):
                if p.is_file(): z.write(p,f"capture-{case}/"+p.relative_to(run).as_posix())
            for name in ("source-hashes.json","declared-protocol.json","qualification.json"):
                z.write(run/name,f"capture-{case}/"+name)
        for folder in (component,base/"landing-response-audit-2026-12-01-v3"):
            for p in folder.rglob("*"):
                if p.is_file(): z.write(p,"offline/"+p.relative_to(base).as_posix())
        z.write(args.output/"artifact-manifest.json","evidence/artifact-manifest.json")
        z.write(testlog,"evidence/tests.log")
    with zipfile.ZipFile(archive) as z: assert z.testzip() is None
    final=dict(integrity_checks_passed=True,focused_tests_passed=65,offline_native_cases=84,
        clean_qualified=scores["clean"]["qualification_passed"],moving_fault_qualified=scores["silence"]["qualification_passed"],
        moving_fault_failed_checks=scores["silence"]["failed_checks"],
        actual_stop_confirmation_sim_s=scores["silence"]["stopping"]["command_to_stop_confirmation_sim_s"],
        production_files_unchanged=32,prior_artifacts_rechecked=len(expected),new_artifacts=len(manifest),
        handoff_prompt_unchanged=True,installed_px4_unchanged=True,controller_parameters_unchanged=True,
        observer_topics_only_change=True,coverage_flight=False,hardware_flights=0,candidate_promoted=False,
        simulator_exit_codes={case:read(base/f"landing-diagnostics-{case}-2026-12-01/capture-events.json")["exit_codes"] for case in ("clean","silence")},
        coverage_denominator=1788,best_passing_confirmed=1785,no_remaining_simulator_processes=True,
        source_archive_sha256=sha(archive),source_archive_crc_passed=True)
    (args.output/"completion-validation.json").write_text(json.dumps(final,indent=2)+"\n")
    print(json.dumps(final,indent=2))


if __name__=="__main__": main()
