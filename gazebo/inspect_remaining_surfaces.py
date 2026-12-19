"""Audit measured surface candidates for the three latest recorded conflicts."""
import json
import sys
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from drone_inspection.gps_free_map import nearby_faces, face_neighbors, nearby_supported_plane


def main():
    root = Path("output/gazebo")
    run = root / "lidar-east-wall-surface-seams"
    cases = json.loads((root / "surface-seams-gap-trace/rays.json").read_text())
    report = []
    for case in cases:
        previous = json.loads((run / f"handoff_map-{case['checkpoint'] - 1:02d}.json").read_text())
        free = set(map(tuple, previous["free"]))
        counts = Counter({(a, s, tuple(c)): n for a, s, c, n in previous["surface_counts"]
                          if tuple(c) not in free})
        for row in case["rays"]:
            start = tuple(float(row[f"sensor_{a}_m"]) for a in "xyz")
            end = tuple(float(row[f"endpoint_{a}_m"]) for a in "xyz")
            axis = int(row["surface_axis"]) if row["surface_axis"] else None
            candidates = []
            for face, tolerance in nearby_faces(start, end, range(3), neighboring_tiles=True):
                support = [(f, counts[f]) for f in (face, *face_neighbors(face, end, tolerance)) if counts[f]]
                candidates.append(dict(face=face, support=support))
            report.append(dict(checkpoint=case["checkpoint"], cell=case["voxel"],
                               time_ns=row["scan_time_ns"], axis=axis, candidates=candidates,
                               unrestricted=nearby_supported_plane(start, end, counts, neighboring_tiles=True),
                               normal_restricted=nearby_supported_plane(start, end, counts, axis,
                                                                       neighboring_tiles=True)))
    target = root / "remaining-surface-audit"
    target.mkdir(exist_ok=False)
    (target / "candidates.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
