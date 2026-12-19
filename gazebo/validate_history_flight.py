"""Validate the archived history-policy flight without rescoring old captures."""
import argparse
import hashlib
import json
import subprocess
import zipfile
from pathlib import Path

from check_surface_normals import unchanged_evidence_rules


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def validate(run):
    output = run / "source-validation.json"
    if output.exists():
        raise FileExistsError(output)
    hashes = json.loads((run / "source-hashes.json").read_text())
    assert len(hashes) == 31
    assert all(digest(Path(p)) == h for p, h in hashes.items())
    archive_path = run / "production-source.zip"
    with zipfile.ZipFile(archive_path) as archive:
        assert archive.testzip() is None
        assert set(archive.namelist()) == set(hashes)
        assert all(hashlib.sha256(archive.read(p)).hexdigest() == h for p, h in hashes.items())
    preserved = {
        "docs/handoff-prompt.md": "b89acb6afd0c14a567a03c3880b76a5593bc31eeff947d8541ae509b52e13a4b",
        "output/handoff/2026-11-20/source-and-chat.zip": "08e2de419c8fb0decf072a4ae8b6767be50b36be28e1284430e957a815d746ab",
        "output/gazebo/blind-channel-checks-2026-11-28/production-source.zip": "55e7f62a3382703ca160e81eb5aebe1304fa5e32e275987b99a1286d082ad707",
        "output/gazebo/lidar-east-wall-second-view-2026-11-24/production-source.zip": "8634166f7fe095b6118396cdc15a0b7e0e211e3bb15bfdfcbe3c3f0302c04541",
    }
    assert all(digest(Path(p)) == h for p, h in preserved.items())
    for p in preserved:
        if p.endswith(".zip"):
            with zipfile.ZipFile(p) as archive:
                assert archive.testzip() is None
    unchanged_evidence_rules(Path("output/gazebo/blind-channel-checks-2026-11-28/production-source.zip"))
    baseline = json.loads(Path("output/gazebo/lidar-east-wall-second-view-2026-11-24/source-hashes.json").read_text())
    changed = sorted(p for p in hashes if hashes[p] != baseline[p])
    assert set(changed) == {"drone_inspection/lidar_views.py", "drone_inspection/gps_free_map.py",
                            "drone_inspection/registered_handoff.py", "drone_inspection/gps_denied_hover.py",
                            "gazebo/run_route.sh"}
    maps = sorted(run.glob("handoff_map-*.json"))
    assert len(maps) == 25
    for path in maps:
        snap = json.loads(path.read_text())
        request = json.loads((run / path.name.replace("handoff_map", "handoff_request")).read_text())
        assert snap["ever_free_surface_exclusion"] is True
        assert snap["surface_normal_consistency"] is False
        assert request["ever_free_surface_exclusion"] is True
    rows = [json.loads(line) for line in Path("output/gazebo/history-half-speed-live-audit-2026-11-28.jsonl").read_text().splitlines()]
    assert sorted(r["checkpoint"] for r in rows) == list(range(1, 26))
    assert all(not r["ever_false_free"] for r in rows)
    routes = [r for r in rows if r["map_clear"] is not None]
    assert len(routes) == 24
    assert all(r["map_clear"] and r["goal_within_budget"] and r["clearance_m"] >= .15 for r in routes)
    summary = json.loads((run / "flight-summary.json").read_text())
    assert summary["accepted_trial"] and summary["landed_and_disarmed"]
    assert summary["reference"] == 1788 and summary["final"] == 1776
    assert not summary["gps_fused"] and summary["lidar_continuous"]
    processes = subprocess.check_output(["ps", "-eo", "pid=,comm=,args="], text=True).splitlines()
    flight_processes = [line.strip() for line in processes if len(line.split(None, 2)) >= 2 and
                        (line.split(None, 2)[1] == "px4" or
                         (line.split(None, 2)[1] in {"gz", "gz-sim-server", "gz-sim"} and " sim" in line))]
    assert not flight_processes, flight_processes
    captures = {name: dict(bytes=(run / name).stat().st_size, sha256=digest(run / name))
                for name in ("scans.jsonl", "poses.jsonl", "flight.ulg")}
    result = dict(passed=True, source_files=31, production_archive_crc_passed=True,
                  production_archive_sha256=digest(archive_path), stable_production_source=True,
                  changed_since_24_november=changed, unchanged_classifier_and_flight_control_ast=True,
                  unchanged_handoff_and_preserved_archives=preserved,
                  fixed_denominator=1788, checkpoints=25, audited_routes=24,
                  ever_false_free=[], independently_unsafe_routes=[],
                  minimum_proposed_geometry_clearance_m=min(r["clearance_m"] for r in routes),
                  history_enabled=True, rejected_normal_veto_enabled=False,
                  original_full_flight_score_passed=True, landed_and_disarmed=True,
                  no_remaining_simulator_processes=True, captures=captures)
    output.write_text(json.dumps(result, indent=2) + "\n")
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    args = parser.parse_args()
    print(json.dumps(validate(args.run), indent=2))
