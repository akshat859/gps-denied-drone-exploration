"""Audit finite-sample verification proposals on fixed recorded maps; no flight."""
import argparse
import copy
import json
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gazebo.check_verification_detours import audit_snapshot, CASES
from gazebo.inspect_verification_options import state_from
from gazebo.verification_stability import StableVerificationView
from drone_inspection.frontier_3d import plan_survey, remaining_route_budget
from drone_inspection.gps_free_map import ENVELOPE_RADIUS_M
from drone_inspection.lidar_views import SampledLidarView
from drone_inspection.multilevel import read_room, free_voxels
from drone_inspection.planned_leg import FREE_INTERIOR_MARGIN_M
from drone_inspection.px4_pose_trial import heading
from drone_inspection.registered_handoff import route_segments
from drone_inspection.replay import LIDAR_OFFSET


def propose(run, cp, *, position_m=0, attitude_deg=0, maps=None, target_cells=None):
    maps = maps or run
    snapshot = json.loads((maps / f"handoff_map-{cp:02d}.json").read_text())
    request = json.loads((run / f"handoff_request-{cp:02d}.json").read_text())
    previous = json.loads((maps / f"handoff_map-{cp-1:02d}.json").read_text()) if cp > 1 else {}
    if not request.get("propose_route", True):
        return None
    state = state_from(snapshot)
    free, blocked = (set(map(tuple, snapshot[k])) for k in ("free", "blocked"))
    yaw = heading(request["poses"][-1][2]) + snapshot["mapping_heading"][1]
    nominal = SampledLidarView(yaw, FREE_INTERIOR_MARGIN_M,
                              available_channels=snapshot.get("view_available_channels"))
    stable = StableVerificationView(yaw, FREE_INTERIOR_MARGIN_M, position_m=position_m,
                                    attitude_deg=attitude_deg,
                                    available_channels=snapshot.get("view_available_channels"))
    def verification(point, targets, traversable, radius, height):
        eligible = state.verification_targets(point, targets)
        return stable.verification_visible(point, eligible, traversable, radius, height)
    def score(point, targets, distance):
        return state.verification_plan(targets, distance)["score"]
    position = tuple(snapshot["position_m"])
    budget = remaining_route_budget(position, request["remaining_route_sections"], 3.)
    started = time.monotonic()
    conflicts = {c for c in blocked if state.history.free[c] >= 3}
    if target_cells is not None:
        conflicts.intersection_update(target_cells)
        previous = {}
    outcome, path, survey = plan_survey(position, free, blocked, 3., ENVELOPE_RADIUS_M,
        view_range_m=5., sensor_height_m=LIDAR_OFFSET[2], view_model=nominal.visible,
        excluded_goals=set(map(tuple, request["visited_goals"])),
        reobserve=conflicts, previous=previous,
        prefer_conflicts=True if target_cells is not None else request.get("reobserve_conflicts", False), max_goal_distance_m=budget,
        verification_view_model=verification, verification_score=score)
    if survey.get("survey_kind") == "conflicts":
        estimate = state.verification_plan(map(tuple, survey["survey_target_voxels"]), survey["survey_full_route_distance_m"])
        survey.update(survey_expected_confirmations=estimate["expected_confirmations"],
                      survey_required_free_scans=estimate["required_free_scans"],
                      survey_target_voxels=estimate["target_cells"],
                      survey_hold_s=4. if survey["survey_transit"] else estimate["hold_s"])
    candidate = copy.copy(snapshot)
    for key in list(candidate):
        if key.startswith("survey_"):
            del candidate[key]
    candidate.update(outcome=outcome, path_m=route_segments(path), candidate_waypoints_m=path, **survey)
    room, obstacles = read_room(Path("gazebo/worlds/partitioned_inspection.sdf"))
    reference = free_voxels(room, obstacles)
    assert len(reference) == 1788 and not (set(map(tuple, snapshot["ever_free"])) - reference)
    checks = audit_snapshot(candidate, room, obstacles)
    if position_m == 0 and attitude_deg == 0 and target_cells is None:
        for key in ("outcome", "candidate_waypoints_m", "survey_goal_m", "survey_kind", "survey_target_voxels",
                    "survey_followup", "survey_resume", "survey_goal_retained", "survey_expected_confirmations",
                    "survey_hold_s", "survey_full_route_distance_m"):
            assert json.loads(json.dumps(candidate.get(key))) == snapshot.get(key), (run.name, cp, key, candidate.get(key), snapshot.get(key))
    old_targets = set(map(tuple, snapshot.get("survey_target_voxels", ())))
    old_visible = (stable.verification_visible(snapshot["survey_goal_m"], old_targets, free-blocked, 5., LIDAR_OFFSET[2])
                   if snapshot.get("survey_kind") == "conflicts" else set())
    row = dict(run=run.name, checkpoint=cp, offline_only=True, position_perturbation_m=position_m,
               attitude_perturbation_deg=attitude_deg, planning_wall_s=time.monotonic()-started,
               recorded_kind=snapshot.get("survey_kind"), recorded_goal=snapshot.get("survey_goal_m"),
               recorded_targets=sorted(old_targets), stable_recorded_targets=sorted(old_visible),
               outcome=outcome, proposal=survey, path_m=candidate["path_m"], checks=checks,
               classification_changed=False, source_confirmed=len(free & reference))
    if target_cells is not None:
        row["isolated_target_query"] = sorted(target_cells)
        row["isolated_targets_found"] = sorted(target_cells.intersection(map(tuple, survey.get("survey_target_voxels", ()))))
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--checkpoint", type=int, nargs="+")
    parser.add_argument("--maps", type=Path)
    parser.add_argument("--target-cell", type=int, nargs=3)
    parser.add_argument("--position-m", type=float, default=.05)
    parser.add_argument("--attitude-deg", type=float, default=.25)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    checkpoints = args.checkpoint or [int(p.stem.rsplit("-", 1)[1]) for p in sorted((args.maps or args.run).glob("handoff_map-*.json"))
                                   if json.loads(p.read_text()).get("survey_kind") == "conflicts"]
    rows = []
    for cp in checkpoints:
        baseline = propose(args.run, cp, maps=args.maps)
        candidate = propose(args.run, cp, position_m=args.position_m, attitude_deg=args.attitude_deg,
                            maps=args.maps, target_cells={tuple(args.target_cell)} if args.target_cell else None)
        rows.append(dict(checkpoint=cp, nominal_reproduced_exactly=baseline is not None, candidate=candidate))
        (args.output / f"checkpoint-{cp:02d}.json").write_text(json.dumps(rows[-1], indent=2) + "\n")
        print(json.dumps(rows[-1]), flush=True)
    (args.output / "summary.json").write_text(json.dumps(dict(offline_only=True, fixed_denominator=1788,
                                                            maps_unchanged=True, rows=rows), indent=2) + "\n")


if __name__ == "__main__":
    main()
