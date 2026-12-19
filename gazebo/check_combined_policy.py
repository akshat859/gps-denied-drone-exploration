"""Evaluate combined-pose views and capped early detours on fixed recorded maps."""
import argparse
import json
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gazebo.check_view_stability import propose as baseline_proposal
from gazebo.check_verification_detours import audit_snapshot
from gazebo.inspect_verification_options import state_from
from drone_inspection.frontier_3d import plan_survey, remaining_route_budget
from drone_inspection.gps_free_map import ENVELOPE_RADIUS_M
from drone_inspection.lidar_views import SampledLidarView
from drone_inspection.multilevel import read_room, free_voxels
from drone_inspection.planned_leg import FREE_INTERIOR_MARGIN_M
from drone_inspection.px4_pose_trial import heading
from drone_inspection.registered_handoff import route_segments
from drone_inspection.replay import LIDAR_OFFSET
from drone_inspection.verification_views import CombinedVerificationView


def propose(run, maps, cp, *, check_control=True):
    if check_control:
        control = baseline_proposal(run, cp, maps=maps)
        if control is None:
            return None
    snapshot = json.loads((maps / f"handoff_map-{cp:02d}.json").read_text())
    request = json.loads((run / f"handoff_request-{cp:02d}.json").read_text())
    previous = json.loads((maps / f"handoff_map-{cp-1:02d}.json").read_text()) if cp > 1 else {}
    state = state_from(snapshot)
    free, blocked = (set(map(tuple, snapshot[k])) for k in ("free", "blocked"))
    yaw = heading(request["poses"][-1][2]) + snapshot["mapping_heading"][1]
    nominal = SampledLidarView(yaw, FREE_INTERIOR_MARGIN_M, available_channels=snapshot.get("view_available_channels"))
    combined = CombinedVerificationView(yaw, FREE_INTERIOR_MARGIN_M,
                                         available_channels=snapshot.get("view_available_channels"))
    def quick(point, targets, traversable, radius, height):
        return combined.quick_visible(point, state.verification_targets(point, targets), traversable, radius, height)
    def refined(point, targets, traversable, radius, height):
        return combined.verification_visible(point, state.verification_targets(point, targets), traversable, radius, height)
    def score(point, targets, distance):
        return state.verification_plan(targets, distance)["score"]
    options = dict(view_range_m=5., sensor_height_m=LIDAR_OFFSET[2], view_model=nominal.visible,
                   excluded_goals=set(map(tuple, request["visited_goals"])),
                   reobserve={c for c in blocked if state.history.free[c] >= 3},
                   prefer_conflicts=request.get("reobserve_conflicts", False),
                   verification_view_model=quick, verification_refine=refined,
                   verification_score=score, early_verification=True)
    position = tuple(snapshot["position_m"])
    budget = remaining_route_budget(position, request["remaining_route_sections"], 3.)
    started = time.monotonic()
    outcome, path, survey = plan_survey(position, free, blocked, 3., ENVELOPE_RADIUS_M,
                                        previous=previous, max_goal_distance_m=budget, **options)
    if survey.get("survey_kind") == "conflicts":
        targets = set(map(tuple, survey["survey_target_voxels"]))
        assert targets <= refined(survey["survey_goal_m"], targets, free-blocked, 5., LIDAR_OFFSET[2])
        estimate = state.verification_plan(targets, survey["survey_full_route_distance_m"])
        survey.update(survey_expected_confirmations=estimate["expected_confirmations"],
                      survey_required_free_scans=estimate["required_free_scans"],
                      survey_target_voxels=estimate["target_cells"],
                      survey_hold_s=4. if survey["survey_transit"] else estimate["hold_s"])
    candidate = dict(snapshot, outcome=outcome, path_m=route_segments(path))
    for key in list(candidate):
        if key.startswith("survey_"):
            del candidate[key]
    candidate.update(survey)
    room, obstacles = read_room(Path("gazebo/worlds/partitioned_inspection.sdf"))
    reference = free_voxels(room, obstacles)
    assert len(reference) == 1788 and not set(map(tuple, snapshot["ever_free"]))-reference
    checks = audit_snapshot(candidate, room, obstacles)
    transitions = {}
    if survey.get("survey_exploration_detour"):
        original = tuple(survey["survey_resume"]["survey_goal_m"])
        assert survey["survey_kind"] == "conflicts" and not survey["survey_transit"]
        assert survey["survey_expected_confirmations"] > 0
        assert original in set(map(tuple, survey["survey_exploration_detours"]))
        prior = dict(survey, free=snapshot["free"])
        after_budget = remaining_route_budget(path[-1], request["remaining_route_sections"]-1, 3.)
        _, resumed_path, resumed = plan_survey(path[-1], free, blocked, 3., ENVELOPE_RADIUS_M,
                                              previous=prior, max_goal_distance_m=after_budget, **options)
        assert resumed.get("survey_goal_m") == original and resumed["survey_kind"] == "unknown"
        assert "survey_resume" not in resumed
        # No observations were added at the detour: resumption must work even
        # when the targets remain disputed. The per-goal cap must survive it.
        _, capped_path, capped = plan_survey(position, free, blocked, 3., ENVELOPE_RADIUS_M,
                                            previous=dict(resumed, free=snapshot["free"]),
                                            max_goal_distance_m=budget, **options)
        assert capped.get("survey_goal_m") == original and "survey_resume" not in capped
        _, cancelled_path, cancelled = plan_survey(position, free, blocked, 3., ENVELOPE_RADIUS_M,
            previous=prior, max_goal_distance_m=budget, **dict(options, verification_refine=lambda *args:set()))
        assert cancelled.get("survey_goal_m") == original and "survey_resume" not in cancelled
        for continuation, metadata in ((resumed_path,resumed),(capped_path,capped),(cancelled_path,cancelled)):
            audit_snapshot(dict(snapshot, **metadata, path_m=route_segments(continuation)), room, obstacles)
        transitions = dict(failed_hold_resumes_exploration=True, per_goal_cap_survives_resume=True,
                           unviewable_detour_resumes_exploration=True)
    return dict(run=run.name, checkpoint=cp, offline_only=True, nominal_reproduced_exactly=check_control,
                recorded_goal=snapshot.get("survey_goal_m"), recorded_kind=snapshot.get("survey_kind"),
                outcome=outcome, proposal=survey, path_m=candidate["path_m"], checks=checks,
                refined_candidate_poses=combined.refined_poses, planning_wall_s=time.monotonic()-started,
                state_transition_checks=transitions, source_confirmed=len(free & reference), map_changed=False)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--maps", type=Path)
    parser.add_argument("--checkpoint", type=int, nargs="+", required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    for cp in args.checkpoint:
        result = propose(args.run, args.maps or args.run, cp)
        (args.output / f"checkpoint-{cp:02d}.json").write_text(json.dumps(result, indent=2)+"\n")
        print(json.dumps(result), flush=True)
