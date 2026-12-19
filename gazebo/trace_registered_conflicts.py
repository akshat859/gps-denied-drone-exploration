"""Reconstruct one handoff's hit rays without changing original maps or captures."""
import argparse
import csv
import json
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from drone_inspection.gps_free_map import provisional_wall_faces
from drone_inspection.registered_handoff import build_snapshot, write_return_trace


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("checkpoint", type=int)
    parser.add_argument("--cells", type=Path, required=True,
                        help="report with lost_free voxel entries")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    targets = {tuple(row["voxel"]) for row in json.loads(args.cells.read_text())["lost_free"]}
    args.output.mkdir(parents=True, exist_ok=False)
    with TemporaryDirectory(prefix="inspection-conflict-trace-") as scratch:
        snap = build_snapshot(args.run, Path(scratch), args.checkpoint)
        original = json.loads((args.run / f"handoff_map-{args.checkpoint:02d}.json").read_text())
        for key in ("free", "blocked", "ever_free", "scan_history", "reconfirmation"):
            assert json.loads(json.dumps(snap[key])) == original[key], key
        output = args.output / "returns.csv"
        write_return_trace(Path(scratch) / "handoff_registered_beams.csv", output, targets)
        rays = list(csv.DictReader(output.open()))
        for row in rays:
            cell = tuple(int(row[key]) for key in ("east_index", "north_index", "height_index"))
            row["wall_options"] = provisional_wall_faces(row, cell)
    result = dict(scoring_only=True, run=args.run.as_posix(), checkpoint=args.checkpoint,
                  targets=sorted(targets), classifications_reproduced_exactly=True, rays=rays)
    (args.output / "rays.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(dict(checkpoint=args.checkpoint, targets=sorted(targets), rays=len(rays),
                          classifications_reproduced_exactly=True)))
