"""Check combined pose samples at one unflown candidate view; no map changes."""
import argparse
import json
import math
import sys
from collections import Counter
from itertools import product
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gazebo.verification_stability import TiltedLidarView
from drone_inspection.planned_leg import FREE_INTERIOR_MARGIN_M
from drone_inspection.px4_pose_trial import heading
from drone_inspection.replay import LIDAR_OFFSET


def analyze(run, cp, goal, cells, position, attitude):
    snapshot = json.loads((run / f"handoff_map-{cp:02d}.json").read_text())
    request = json.loads((run / f"handoff_request-{cp:02d}.json").read_text())
    yaw = heading(request["poses"][-1][2]) + snapshot["mapping_heading"][1]
    free = set(map(tuple, snapshot["free"])) - set(map(tuple, snapshot["blocked"]))
    counts = Counter()
    failures = []
    samples = 0
    for angles in product((-attitude, 0, attitude), repeat=3):
        roll, pitch, delta_yaw = map(math.radians, angles)
        model = TiltedLidarView(yaw+delta_yaw, FREE_INTERIOR_MARGIN_M, roll_rad=roll, pitch_rad=pitch,
                                available_channels=snapshot["view_available_channels"])
        for offset in product((-position, 0, position), repeat=3):
            point = tuple(a+b for a,b in zip(goal, offset))
            visible = model.verification_visible(point, cells, free, 5, LIDAR_OFFSET[2])
            counts.update(visible)
            if visible != cells and len(failures) < 20:
                failures.append(dict(position_offset_m=offset, attitude_offset_deg=angles, missed=sorted(cells-visible)))
            samples += 1
    return dict(offline_only=True, run=str(run), checkpoint=cp, unflown_goal_m=goal, target_cells=sorted(cells),
                samples=samples, position_component_perturbation_m=position, attitude_component_perturbation_deg=attitude,
                target_pass_counts=[dict(voxel=c, passing_samples=counts[c]) for c in sorted(cells)],
                all_targets_pass_all_samples=all(counts[c] == samples for c in cells), first_failures=failures,
                note="Finite combined-sample visibility check on the same measured map. The position box includes corners with larger Euclidean offsets than the axial sample radius. This does not establish measured confirmations or certify every continuous pose.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("checkpoint", type=int)
    parser.add_argument("--goal", type=float, nargs=3, required=True)
    parser.add_argument("--cell", type=int, nargs=3, action="append", required=True)
    parser.add_argument("--position-m", type=float, default=.05)
    parser.add_argument("--attitude-deg", type=float, default=.25)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    result = analyze(args.run, args.checkpoint, args.goal, set(map(tuple, args.cell)), args.position_m, args.attitude_deg)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({k:v for k,v in result.items() if k != "first_failures"}, indent=2))
