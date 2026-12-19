"""Inspect direct versus propagated normals for saved patch-veto decisions."""
import argparse
import csv
import json
import sys
from collections import Counter
from itertools import groupby
from pathlib import Path
from tempfile import TemporaryDirectory

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from drone_inspection.lidar_odometry import surface_axes
from drone_inspection.registered_handoff import build_snapshot


def channel(row):
    return round(float(row["elevation_deg"]) / 15), round(float(row["bearing_deg"]) / 3)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("checkpoint", type=int)
    parser.add_argument("--original-trace", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    original = json.loads(args.original_trace.read_text())
    focus = {(int(r["scan_time_ns"]), *channel(r)): r for r in original["rays"]}
    counts, selected = Counter(), []
    with TemporaryDirectory(prefix="inspection-normal-vetoes-") as scratch:
        build_snapshot(args.run, Path(scratch), args.checkpoint, surface_normal_consistency=True)
        with (Path(scratch) / "handoff_registered_beams.csv").open() as stream:
            for stamp, group in groupby(csv.DictReader(stream), lambda r:int(r["scan_time_ns"])):
                rows = list(group)
                points = {channel(r): tuple(float(r[f"endpoint_{a}_m"]) for a in "xyz")
                          for r in rows if r["hit"] == "1"}
                direct = dict(surface_axes(points))
                for row in rows:
                    key = stamp, *channel(row)
                    normal = direct.get(channel(row))
                    if row.get("rejected_surface_patch"):
                        counts["all_rejected"] += 1
                        counts["direct_normal" if normal is not None else "propagated_normal"] += 1
                    if key in focus:
                        old = focus[key]
                        for axis in "xyz":
                            assert abs(float(row[f"endpoint_{axis}_m"])-float(old[f"endpoint_{axis}_m"])) < 1e-9
                        selected.append(dict(scan_time_ns=stamp, channel=channel(row), direct_axis=normal,
                                             supported_axis=row.get("surface_axis"), old_patch=old["surface_patch"],
                                             new_patch=row.get("surface_patch"),
                                             rejected_patch=row.get("rejected_surface_patch")))
    assert len(selected) == len(focus)
    result = dict(scoring_only=True, run=str(args.run), checkpoint=args.checkpoint,
                  original_focus_rays=len(focus), counts=dict(counts),
                  focused_rejections=sum(bool(r["rejected_patch"]) for r in selected),
                  focused_direct_rejections=sum(bool(r["rejected_patch"]) and r["direct_axis"] is not None for r in selected),
                  rays=selected)
    (args.output / "vetoes.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({k:v for k,v in result.items() if k != "rays"}, indent=2))


if __name__ == "__main__":
    main()
