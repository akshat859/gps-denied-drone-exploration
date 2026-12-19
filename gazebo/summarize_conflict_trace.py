"""Summarize saved return attribution; reference geometry is for scoring only."""
import argparse
import json
from collections import Counter
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    trace = json.loads(args.trace.read_text())
    groups = {}
    for ray in trace["rays"]:
        cell = tuple(int(ray[key]) for key in ("east_index", "north_index", "height_index"))
        groups.setdefault(cell, []).append(ray)
    rows = []
    for cell, rays in sorted(groups.items()):
        rows.append(dict(voxel=cell, rays=len(rays), distinct_scans=len({r["scan_time_ns"] for r in rays}),
                         endpoint_bounds_m={axis: [min(float(r[f"endpoint_{axis}_m"]) for r in rays),
                                                  max(float(r[f"endpoint_{axis}_m"]) for r in rays)]
                                            for axis in "xyz"},
                         surface_axes=dict(Counter(r["surface_axis"] or "unassigned" for r in rays)),
                         surface_patches=dict(Counter(r["surface_patch"] or "unassigned" for r in rays)),
                         provisional_wall_options=sum(bool(r["wall_options"]) for r in rays)))
    result = dict(scoring_only=True, source_trace=str(args.trace), checkpoint=trace["checkpoint"],
                  classifications_reproduced_exactly=trace["classifications_reproduced_exactly"], cells=rows)
    args.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
