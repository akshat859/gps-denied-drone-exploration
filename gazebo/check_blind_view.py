"""Reproduce a saved verification promise using measured channel availability."""
import argparse
import json
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from drone_inspection.lidar_views import SampledLidarView
from drone_inspection.planned_leg import FREE_INTERIOR_MARGIN_M
from drone_inspection.px4_pose_trial import heading
from drone_inspection.registered_handoff import build_snapshot
from gazebo.check_verification_detours import audit_snapshot
from drone_inspection.multilevel import read_room


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("checkpoint", type=int)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    old = json.loads((args.run / f"handoff_map-{args.checkpoint:02d}.json").read_text())
    request = json.loads((args.run / f"handoff_request-{args.checkpoint:02d}.json").read_text())
    with TemporaryDirectory(prefix="inspection-blind-view-") as scratch:
        new = build_snapshot(args.run, Path(scratch), args.checkpoint)
    unchanged = ("free", "blocked", "ever_free", "scan_history", "reconfirmation")
    for key in unchanged:
        assert json.loads(json.dumps(new[key])) == old[key], key
    yaw = heading(request["poses"][-1][2]) + new["mapping_heading"][1]
    channels = set(map(tuple, new["view_available_channels"]))
    free = set(map(tuple, new["free"])) - set(map(tuple, new["blocked"]))
    targets = set(map(tuple, old["survey_target_voxels"]))
    nominal = SampledLidarView(yaw, FREE_INTERIOR_MARGIN_M)
    measured = SampledLidarView(yaw, FREE_INTERIOR_MARGIN_M, available_channels=channels)
    old_goal = old["survey_goal_m"]
    nominal_targets = nominal.verification_visible(old_goal, targets, free, 5, .315)
    measured_targets = measured.verification_visible(old_goal, targets, free, 5, .315)
    room, obstacles = read_room(Path("gazebo/worlds/partitioned_inspection.sdf"))
    result = dict(run=str(args.run), checkpoint=args.checkpoint, scoring_only=True,
                  unchanged_classification_fields=list(unchanged), heading_rad=yaw,
                  old_goal_m=old_goal, old_targets=sorted(targets),
                  nominal_visible_targets=sorted(nominal_targets),
                  measured_channel_visible_targets=sorted(measured_targets),
                  available_channels=len(channels),
                  excluded_recorded_blind_channels=sorted({(-1, 115), (-1, 116)} - channels),
                  new_goal_m=new.get("survey_goal_m"), new_kind=new.get("survey_kind"),
                  new_targets=new.get("survey_target_voxels"), new_followup=new.get("survey_followup"),
                  new_expected_confirmations=new.get("survey_expected_confirmations"),
                  new_path_m=new["path_m"], route_checks=audit_snapshot(new, room, obstacles))
    assert nominal_targets and not measured_targets
    assert {(-1, 115), (-1, 116)}.isdisjoint(channels)
    assert new.get("survey_goal_m") != old_goal
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
