"""Read-only pose sensitivity audit of a recorded verification prediction."""
import argparse
import csv
import json
import math
import sys
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from drone_inspection.lidar_views import SampledLidarView
from drone_inspection.planned_leg import FREE_INTERIOR_MARGIN_M
from drone_inspection.px4_pose_trial import heading
from drone_inspection.replay import LIDAR_OFFSET


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    args = parser.parse_args()
    output = args.trace / "pose-sensitivity.json"
    if output.exists():
        raise FileExistsError(output)
    trace = json.loads((args.trace / "view-trace.json").read_text())
    run, cp = Path(trace["run"]), trace["selection_checkpoint"]
    snap = json.loads((run / f"handoff_map-{cp:02d}.json").read_text())
    request = json.loads((run / f"handoff_request-{cp:02d}.json").read_text())
    yaw = heading(request["poses"][-1][2]) + snap["mapping_heading"][1]
    goal, cell = trace["goal_m"], tuple(trace["target"])
    free = set(map(tuple, snap["free"])) - set(map(tuple, snap["blocked"]))
    rows = []
    for axis in range(3):
        for shift in (-.05, -.02, -.01, 0, .01, .02, .05):
            point = list(goal)
            point[axis] += shift
            model = SampledLidarView(yaw, FREE_INTERIOR_MARGIN_M, available_channels=snap["view_available_channels"])
            visible = cell in model.verification_visible(point, {cell}, free, 5, LIDAR_OFFSET[2])
            rows.append(dict(axis="xyz"[axis], shift_m=shift, predicted_visible=visible))
    for degrees in (-.5, -.25, -.1, 0, .1, .25, .5):
        model = SampledLidarView(yaw + math.radians(degrees), FREE_INTERIOR_MARGIN_M,
                                available_channels=snap["view_available_channels"])
        rows.append(dict(axis="yaw", shift_deg=degrees,
                         predicted_visible=cell in model.verification_visible(goal, {cell}, free, 5, LIDAR_OFFSET[2])))
    measured = list(csv.DictReader((args.trace / "predicted-channel-rays.csv").open()))
    near_top = [r for r in measured if abs(float(r["endpoint_z_m"]) - 1) < .03 and
                3.5 <= float(r["endpoint_x_m"]) <= 5.5 and 1.5 <= float(r["endpoint_y_m"]) <= 4.5]
    result = dict(scoring_only=True, target=cell, goal_m=goal, nominal_heading_rad=yaw,
                  perturbations=rows, recorded_channel_rays=len(measured),
                  measured_endpoints_near_reference_platform_top=len(near_top),
                  measured_surface_patch_counts=dict(Counter(r["surface_patch"] or "unattributed" for r in measured)),
                  reference_used_for_endpoint_audit_only=True,
                  note="Perturbations test the unchanged predictor on the same measured map, without adding free evidence or proposing a flight. Platform bounds are independent postflight evaluation geometry.")
    output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
