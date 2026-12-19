"""Read-only independent audits of completed maps from the current trial."""
import argparse
import hashlib
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from check_verification_detours import audit_snapshot
from drone_inspection.multilevel import read_room, free_voxels


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    hashes = json.loads((args.run / "source-hashes.json").read_text())
    assert all(hashlib.sha256(Path(p).read_bytes()).hexdigest() == h for p,h in hashes.items()), "production source changed"
    seen = set()
    if args.output.exists():
        seen = {r["checkpoint"] for r in map(json.loads,args.output.read_text().splitlines())}
    room, obstacles = read_room(Path("gazebo/worlds/partitioned_inspection.sdf"))
    reference = free_voxels(room, obstacles)
    assert len(reference) == 1788
    new = []
    for path in sorted(args.run.glob("handoff_map-*.json")):
        checkpoint = int(path.stem.rsplit("-",1)[1])
        if checkpoint in seen:
            continue
        try:
            snapshot = json.loads(path.read_text())
        except json.JSONDecodeError:
            continue  # The flight may still be writing the newest snapshot.
        assert not (set(map(tuple,snapshot["ever_free"])) - reference), "false-free cell"
        assert snapshot.get("ever_free_surface_exclusion") is True, "history policy not enabled"
        assert snapshot.get("surface_normal_consistency") is False, "rejected veto policy unexpectedly enabled"
        request = json.loads((args.run / path.name.replace("handoff_map", "handoff_request")).read_text())
        assert request["ever_free_surface_exclusion"] is True
        row = dict(checkpoint=checkpoint, confirmed=len(set(map(tuple,snapshot["free"])) & reference),
                   ever_false_free=[], outcome=snapshot["outcome"], kind=snapshot.get("survey_kind"),
                   goal=snapshot.get("survey_goal_m"), **audit_snapshot(snapshot,room,obstacles))
        with args.output.open("a") as stream:
            stream.write(json.dumps(row) + "\n")
        new.append(row)
    print(json.dumps(dict(new_checkpoints=new, previously_audited=len(seen))), flush=True)


if __name__ == "__main__":
    main()
