"""Chronologically replay captures and audit bounded verification detours."""
import hashlib
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from tempfile import TemporaryDirectory

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from drone_inspection.frontier_3d import plan
from drone_inspection.gps_free_map import ENVELOPE_RADIUS_M
from drone_inspection.multilevel import read_room, free_voxels
from drone_inspection.registered_handoff import build_snapshot, leg_envelope_confirmed
from drone_inspection.vertical_trial import clearance_bound

CASES = (("lidar-east-wall-balanced-goals", "depth-edge-failure-replay"),
         ("lidar-east-wall-balanced-depth-guard", "lidar-east-wall-balanced-depth-guard"),
         ("lidar-east-wall-confirmation-rate", "lidar-east-wall-confirmation-rate"),
         ("lidar-east-wall-surface-seams", "lidar-east-wall-surface-seams"),
         ("lidar-east-wall-local-verification", "lidar-east-wall-local-verification"),
         ("lidar-east-wall-second-view-2026-11-24", "lidar-east-wall-second-view-2026-11-24"))


def audit_snapshot(snapshot, room, obstacles):
    free = set(map(tuple, snapshot["free"]))
    blocked = set(map(tuple, snapshot["blocked"]))
    path = snapshot["path_m"]
    budget = snapshot.get("survey_goal_budget_m")
    distance = snapshot.get("survey_full_route_distance_m")
    result = dict(map_clear=leg_envelope_confirmed(path, free) if path else None,
                  clearance_m=clearance_bound(path, room, obstacles) if path else None,
                  goal_within_budget=distance <= budget + 1e-9
                  if distance is not None and budget is not None else None)
    if path:
        assert result["map_clear"] and result["clearance_m"] >= .15
        assert result["goal_within_budget"] is not False
        assert sum(__import__("math").dist(a, b) for a, b in zip(path, path[1:])) <= 3 + 1e-9
    if snapshot.get("survey_followup"):
        assert path and snapshot["survey_kind"] == "conflicts"
        assert not snapshot["survey_transit"] and distance <= 3 + 1e-9
        assert snapshot["survey_expected_confirmations"] > 0
        assert tuple(path[-1]) == tuple(snapshot["survey_goal_m"])
        result["followup_goal"] = snapshot["survey_goal_m"]
    resume = snapshot.get("survey_resume")
    if resume:
        _, onward = plan(tuple(snapshot["survey_goal_m"]), free, blocked, max(0, budget - 3),
                         ENVELOPE_RADIUS_M, target_goal=tuple(resume["survey_goal_m"]),
                         require_clear_descent=True)
        assert onward and leg_envelope_confirmed(onward, free)
        result["resume_clearance_m"] = clearance_bound(onward, room, obstacles)
        assert result["resume_clearance_m"] >= .15
        result["resume_goal"] = resume["survey_goal_m"]
    return result


def replay(case):
    source, baseline, output = case
    run = Path("output/gazebo") / source
    target = Path(output) / source
    target.mkdir()
    room, obstacles = read_room(Path("gazebo/worlds/partitioned_inspection.sdf"))
    reference = free_voxels(room, obstacles)
    assert len(reference) == 1788
    rows = []
    with TemporaryDirectory(prefix="inspection-local-verification-") as scratch:
        for original in sorted((Path("output/gazebo") / baseline).glob("handoff_map-*.json")):
            cp = int(original.stem.rsplit("-", 1)[1])
            snap = build_snapshot(run, Path(scratch), cp, map_dir=target)
            (target / original.name).write_text(json.dumps(snap, indent=2) + "\n")
            old = json.loads(original.read_text())
            false = set(map(tuple, snap["ever_free"])) - reference
            assert not false, (source, cp, false)
            checks = audit_snapshot(snap, room, obstacles)
            if source in ("lidar-east-wall-surface-seams", "lidar-east-wall-local-verification",
                          "lidar-east-wall-second-view-2026-11-24"):
                for key in ("free", "blocked", "ever_free", "scan_history", "reconfirmation"):
                    assert json.loads(json.dumps(snap[key])) == old[key], (source, cp, key)
            row = dict(checkpoint=cp, confirmed=len(set(map(tuple, snap["free"])) & reference),
                       false_free=sorted(false),
                       available_view_channels=(len(snap["view_available_channels"])
                                                if snap.get("view_available_channels") is not None else None),
                       **checks)
            rows.append(row)
            (target / "checks.json").write_text(json.dumps(rows, indent=2) + "\n")
            print(json.dumps(dict(source=source, **row)), flush=True)
    result = dict(source=source, checkpoints=len(rows), final=rows[-1]["confirmed"],
                  ever_false_free=[], proposed_routes=sum(r["map_clear"] is not None for r in rows),
                  detour_proposals=sum("resume_goal" in r for r in rows),
                  followup_proposals=sum("followup_goal" in r for r in rows),
                  minimum_geometry_clearance_m=min(r["clearance_m"] for r in rows if r["clearance_m"] is not None))
    (target / "summary.json").write_text(json.dumps(result, indent=2) + "\n")
    return result


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    files = [*Path("drone_inspection").glob("*.py"), *Path("gazebo").glob("*.py"),
             *Path("gazebo").glob("*.sh"), *Path("gazebo/worlds").glob("*.sdf")]
    hashes = {p.as_posix(): hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(files)}
    (args.output / "source-hashes.json").write_text(json.dumps(hashes, indent=2) + "\n")
    with ProcessPoolExecutor(max_workers=3) as pool:
        results = list(pool.map(replay, ((a, b, str(args.output)) for a, b in CASES)))
    (args.output / "summary.json").write_text(json.dumps(results, indent=2) + "\n")
    print(json.dumps(results), flush=True)
