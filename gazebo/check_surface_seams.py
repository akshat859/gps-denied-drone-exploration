"""Replay registered flight maps to audit the contiguous surface-seam correction.

Recorded scans and estimated poses drive mapping. The SDF is read only here for
independent scoring, never by build_snapshot or the live planner.
"""
import argparse
import hashlib
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from tempfile import TemporaryDirectory

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from drone_inspection.multilevel import read_room, free_voxels
from drone_inspection.registered_handoff import build_snapshot, leg_envelope_confirmed
from drone_inspection.vertical_trial import clearance_bound

CASES = (("lidar-east-wall-balanced-goals", "depth-edge-failure-replay"),
         ("lidar-east-wall-balanced-depth-guard", "lidar-east-wall-balanced-depth-guard"),
         ("lidar-east-wall-confirmation-rate", "lidar-east-wall-confirmation-rate"))


def replay(case):
    source, baseline, output = case
    run = Path("output/gazebo") / source
    target = Path(output) / source
    target.mkdir(parents=True, exist_ok=True)
    room, obstacles = read_room(Path("gazebo/worlds/partitioned_inspection.sdf"))
    reference = free_voxels(room, obstacles)
    rows = []
    with TemporaryDirectory(prefix="inspection-surface-seam-") as scratch:
        for original in sorted((Path("output/gazebo") / baseline).glob("handoff_map-*.json")):
            checkpoint = int(original.stem.rsplit("-", 1)[1])
            file = target / original.name
            if file.exists():
                snapshot = json.loads(file.read_text())
            else:
                snapshot = build_snapshot(run, Path(scratch), checkpoint, map_dir=target)
                file.write_text(json.dumps(snapshot, indent=2) + "\n")
            old = json.loads(original.read_text())
            free, ever = (set(map(tuple, snapshot[name])) for name in ("free", "ever_free"))
            path = snapshot["path_m"]
            clearance = clearance_bound(path, room, obstacles) if path else None
            budget, distance = (snapshot.get(name) for name in
                                ("survey_goal_budget_m", "survey_full_route_distance_m"))
            row = dict(checkpoint=checkpoint, confirmed=len(free & reference),
                       baseline=len(set(map(tuple, old["free"])) & reference),
                       false_free=sorted(ever - reference), clearance_m=clearance,
                       map_clear=leg_envelope_confirmed(path, free) if path else None,
                       goal_within_budget=distance <= budget + 1e-9
                       if distance is not None and budget is not None else None)
            rows.append(row)
            (target / "checks.json").write_text(json.dumps(rows, indent=2) + "\n")
            print(json.dumps(dict(source=source, **row)), flush=True)
            if row["false_free"] or path and (not row["map_clear"] or clearance < .15
                                               or row["goal_within_budget"] is False):
                raise RuntimeError(f"Replay rejected: {source} checkpoint {checkpoint}")
    result = dict(source=source, checkpoints=len(rows), baseline_final=rows[-1]["baseline"],
                  final=rows[-1]["confirmed"], gain=rows[-1]["confirmed"] - rows[-1]["baseline"],
                  ever_false_free=sorted({tuple(c) for row in rows for c in row["false_free"]}),
                  proposed_routes=sum(row["map_clear"] is not None for row in rows),
                  minimum_geometry_clearance_m=min(row["clearance_m"] for row in rows
                                                   if row["clearance_m"] is not None))
    (target / "summary.json").write_text(json.dumps(result, indent=2) + "\n")
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("output/gazebo/surface-seam-checks"))
    args = parser.parse_args()
    output = args.output
    output.mkdir(parents=True, exist_ok=True)
    files = (list(Path("drone_inspection").glob("*.py")) + list(Path("gazebo").glob("*.sh"))
             + list(Path("gazebo/worlds").glob("*.sdf")))
    hashes = {file.as_posix(): hashlib.sha256(file.read_bytes()).hexdigest() for file in sorted(files)}
    provenance = output / "source-hashes.json"
    if provenance.exists():
        if json.loads(provenance.read_text()) != hashes:
            parser.error("source changed; use a new --output directory for the new replay")
    elif any(output.glob("*/handoff_map-*.json")):
        parser.error("existing maps have no source provenance; use a new --output directory")
    else:
        provenance.write_text(json.dumps(hashes, indent=2) + "\n")
    with ProcessPoolExecutor(max_workers=3) as pool:
        results = list(pool.map(replay, ((source, baseline, str(output)) for source, baseline in CASES)))
    (output / "summary.json").write_text(json.dumps(results, indent=2) + "\n")
    print(json.dumps(results, indent=2), flush=True)
