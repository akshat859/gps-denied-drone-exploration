"""Preserve integrity checks separately from the rejected flight score."""
import argparse
import hashlib
import json
import subprocess
import zipfile
from pathlib import Path


def digest(path):
    with Path(path).open("rb") as stream:
        return hashlib.file_digest(stream,"sha256").hexdigest()


def validate(run, live_audit):
    output=run/"completion-validation.json"
    assert not output.exists()
    hashes=json.loads((run/"source-hashes.json").read_text())
    assert len(hashes)==32 and all(digest(p)==h for p,h in hashes.items())
    archive=run/"production-source.zip"
    assert digest(archive)=="78d0f67808cc0dc6def0370f447dcf0c3849c9402ebfdd5195aa7e9e36cfa461"
    with zipfile.ZipFile(archive) as z:
        assert z.testzip() is None and set(z.namelist())==set(hashes)
        assert all(hashlib.sha256(z.read(p)).hexdigest()==h for p,h in hashes.items())
    preserved={
        "docs/handoff-prompt.md":"b89acb6afd0c14a567a03c3880b76a5593bc31eeff947d8541ae509b52e13a4b",
        "output/handoff/2026-11-20/source-and-chat.zip":"08e2de419c8fb0decf072a4ae8b6767be50b36be28e1284430e957a815d746ab",
        "output/gazebo/lidar-east-wall-history-half-speed-2026-11-28/production-source.zip":"e8d9ac38de83f49310b20507db0b8958f6d1024be67481541e0113e870c0918f",
        "output/gazebo/lidar-east-wall-second-view-2026-11-24/production-source.zip":"8634166f7fe095b6118396cdc15a0b7e0e211e3bb15bfdfcbe3c3f0302c04541"}
    assert all(digest(p)==h for p,h in preserved.items())
    summary=json.loads((run/"flight-summary.json").read_text())
    assert summary["reference"]==1788 and summary["final"]==1763
    assert summary["passed"] is False and summary["accepted_trial"] is False
    assert summary["landed_and_disarmed"] and summary["completed_routes"]==summary["requested_routes"]==24
    rows=[json.loads(line) for line in live_audit.read_text().splitlines()]
    assert [r["checkpoint"] for r in rows]==list(range(1,26))
    assert all(not r["ever_false_free"] for r in rows)
    routes=[r for r in rows if r["map_clear"] is not None]
    assert len(routes)==24 and all(r["map_clear"] and r["clearance_m"]>=.15 and r["goal_within_budget"] for r in routes)
    assert all(r["combined_target_views_checked"] for r in rows if r["kind"]=="conflicts")
    for cp in range(1,26):
        snap=json.loads((run/f"handoff_map-{cp:02d}.json").read_text())
        request=json.loads((run/f"handoff_request-{cp:02d}.json").read_text())
        assert snap["stable_verification"] and snap["ever_free_surface_exclusion"] and not snap["surface_normal_consistency"]
        assert request["stable_verification"] and request["ever_free_surface_exclusion"]
    leg=json.loads((run/"leg_report.json").read_text())
    failed=[]
    for hi,handoff in enumerate(leg["registered_sortie"]["handoffs"],1):
        for si,segment in enumerate(handoff.get("segments",()),1):
            if not segment["score"]["passed"]:
                failed.append(dict(handoff=hi,segment=si,start_ns=segment["leg_start_ns"],
                                   score=segment["score"]))
    assert len(failed)==1 and (failed[0]["handoff"],failed[0]["segment"])==(21,3)
    assert failed[0]["score"]["minimum_sampled_airframe_clearance_m"]<.15
    assert failed[0]["score"]["maximum_distance_to_leg_m"]<.15
    visits=json.loads((run/"verification-outcomes.json").read_text())["visits"]
    assert len(visits)==5 and all(r["reached"] and r["actual_target_confirmations"]==r["expected_confirmations"] for r in visits)
    targets={tuple(t["voxel"]) for r in visits for t in r["targets"]}
    assert len(targets)==8 and all(t["final"]["classification"]=="free" for r in visits for t in r["targets"])
    px4log=(run/"px4.log").read_text()
    assert "closed logfile" in px4log.lower() and "Exiting NOW" in px4log
    processes=subprocess.check_output(["ps","-eo","pid=,comm=,args="],text=True).splitlines()
    owned=[p for p in processes if len(p.split(None,2))>=2 and
           (p.split(None,2)[1]=="px4" or (p.split(None,2)[1] in ("gz","gz-sim","gz-sim-server") and " sim" in p))]
    assert not owned,owned
    captures={name:dict(bytes=(run/name).stat().st_size,sha256=digest(run/name))
              for name in ("scans.jsonl","poses.jsonl","flight.ulg")}
    result=dict(integrity_checks_passed=True,original_full_flight_score_passed=False,accepted_trial=False,
                rejected_for="measured airframe clearance below unchanged 0.150 m requirement",
                fixed_denominator=1788,final_confirmed=1763,best_passing_confirmed=1785,
                production_files=32,production_source_stable=True,production_archive_crc_passed=True,
                production_archive_sha256=digest(archive),preserved_hashes=preserved,
                map_checkpoints=25,audited_proposals=24,ever_false_free=[],unsafe_proposals=[],
                minimum_proposed_geometry_clearance_m=min(r["clearance_m"] for r in routes),
                failed_segments=failed,landed_and_disarmed=True,no_remaining_simulator_processes=True,
                early_exploration_detours=3,verification_visits=5,predicted_target_instances=9,
                confirmed_target_instances_at_arrival=9,unique_targets_confirmed_and_finally_free=8,
                captures=captures)
    output.write_text(json.dumps(result,indent=2)+"\n")
    return result


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run",type=Path)
    parser.add_argument("--live-audit",type=Path,required=True)
    args=parser.parse_args()
    result=validate(args.run,args.live_audit)
    print(json.dumps({k:v for k,v in result.items() if k not in ("failed_segments","preserved_hashes","captures")},indent=2))
