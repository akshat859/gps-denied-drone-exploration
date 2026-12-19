"""Compare saved verification predictions under nominal and measured channels."""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from drone_inspection.lidar_views import SampledLidarView
from drone_inspection.planned_leg import FREE_INTERIOR_MARGIN_M
from drone_inspection.px4_pose_trial import heading
from drone_inspection.replay import LIDAR_OFFSET


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("replay", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    rows = []
    for path in sorted(args.run.glob("handoff_map-*.json")):
        old = json.loads(path.read_text())
        new = json.loads((args.replay / path.name).read_text())
        if old.get("survey_kind") != "conflicts" or not old.get("survey_target_voxels"):
            continue
        for key in ("free", "blocked", "scan_history", "reconfirmation"):
            assert new[key] == old[key], (path, key)
        request = json.loads((args.run / path.name.replace("handoff_map", "handoff_request")).read_text())
        yaw = heading(request["poses"][-1][2]) + old["mapping_heading"][1]
        free = set(map(tuple, old["free"])) - set(map(tuple, old["blocked"]))
        targets = set(map(tuple, old["survey_target_voxels"]))
        nominal = SampledLidarView(yaw, FREE_INTERIOR_MARGIN_M)
        measured = SampledLidarView(yaw, FREE_INTERIOR_MARGIN_M,
                                   available_channels=new.get("view_available_channels"))
        arguments = (old["survey_goal_m"], targets, free, 5, LIDAR_OFFSET[2])
        nominal_visible = nominal.verification_visible(*arguments)
        measured_visible = measured.verification_visible(*arguments)
        rows.append(dict(checkpoint=path.name, old_goal_m=old["survey_goal_m"],
                         old_followup=old.get("survey_followup", False),
                         old_target_voxels=sorted(targets), nominal_visible=sorted(nominal_visible),
                         measured_channel_visible=sorted(measured_visible),
                         removed_visibility=sorted(nominal_visible - measured_visible),
                         added_visibility=sorted(measured_visible - nominal_visible),
                         new_goal_m=new.get("survey_goal_m"), new_followup=new.get("survey_followup", False)))
    result = dict(scoring_only=True, run=str(args.run), replay=str(args.replay),
                  verification_checkpoints=len(rows),
                  checkpoints_losing_all_nominal_target_views=sum(bool(r["nominal_visible"]) and
                                                                  not r["measured_channel_visible"] for r in rows),
                  checkpoints_with_removed_visibility=sum(bool(r["removed_visibility"]) for r in rows),
                  checkpoints_with_added_visibility=sum(bool(r["added_visibility"]) for r in rows),
                  rows=rows)
    args.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({k: v for k, v in result.items() if k != "rows"}, indent=2))


if __name__ == "__main__":
    main()
