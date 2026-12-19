"""Inspect bounded verification opportunities while an exploration goal is retained."""
import argparse
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gazebo.inspect_verification_options import state_from
from gazebo.verification_stability import StableVerificationView
from drone_inspection.frontier_3d import plan, remaining_route_budget
from drone_inspection.gps_free_map import ENVELOPE_RADIUS_M
from drone_inspection.multilevel import read_room
from drone_inspection.planned_leg import FREE_INTERIOR_MARGIN_M
from drone_inspection.px4_pose_trial import heading
from drone_inspection.registered_handoff import leg_envelope_confirmed
from drone_inspection.replay import LIDAR_OFFSET
from drone_inspection.vertical_trial import clearance_bound


def opportunity(run, cp):
    snap = json.loads((run / f"handoff_map-{cp:02d}.json").read_text())
    previous = json.loads((run / f"handoff_map-{cp-1:02d}.json").read_text())
    request = json.loads((run / f"handoff_request-{cp:02d}.json").read_text())
    row = dict(checkpoint=cp, eligible=False, candidate_found=False)
    if snap.get("survey_kind") != "unknown" or not snap.get("survey_goal_retained") or snap.get("survey_resume"):
        return row
    row["eligible"] = True
    free, blocked = (set(map(tuple, snap[k])) for k in ("free", "blocked"))
    newly_disputed = blocked.intersection(map(tuple, previous["free"]))
    row["newly_disputed_formerly_free"] = sorted(newly_disputed)
    if not newly_disputed:
        return row
    state = state_from(snap)
    yaw = heading(request["poses"][-1][2]) + snap["mapping_heading"][1]
    model = StableVerificationView(yaw, FREE_INTERIOR_MARGIN_M, position_m=.05, attitude_deg=.25,
                                   available_channels=snap["view_available_channels"])
    def view(point, targets, traversable, radius, height):
        return model.verification_visible(point, state.verification_targets(point, targets), traversable, radius, height)
    def score(point, targets, distance):
        return state.verification_plan(targets, distance)["score"]
    position = tuple(snap["position_m"])
    budget = remaining_route_budget(position, request["remaining_route_sections"], 3.)
    _, local = plan(position, free, blocked, min(3., budget), ENVELOPE_RADIUS_M, view_range_m=5.,
                    sensor_height_m=LIDAR_OFFSET[2], view_model=view, revisit_visible=True, require_clear_descent=True,
                    excluded_goals=set(map(tuple, request["visited_goals"])),
                    observation_targets=newly_disputed, observation_score=score)
    if not local:
        return row
    distance = sum(math.dist(a,b) for a,b in zip(local, local[1:]))
    targets = view(local[-1], newly_disputed, free-blocked, 5., LIDAR_OFFSET[2])
    estimate = state.verification_plan(targets, distance)
    original_goal = tuple(snap["survey_goal_m"])
    _, onward = plan(local[-1], free, blocked, max(0, budget-3.), ENVELOPE_RADIUS_M,
                     target_goal=original_goal, require_clear_descent=True)
    if not onward or estimate["expected_confirmations"] <= 0:
        return row
    assert leg_envelope_confirmed(local, free) and leg_envelope_confirmed(onward, free)
    room, obstacles = read_room(Path("gazebo/worlds/partitioned_inspection.sdf"))
    local_clearance = clearance_bound(local, room, obstacles)
    onward_clearance = clearance_bound(onward, room, obstacles)
    assert local_clearance >= .15 and onward_clearance >= .15
    row.update(candidate_found=True, local_goal_m=local[-1], local_path_m=local, local_distance_m=distance,
               target_cells=estimate["target_cells"], expected_confirmations=estimate["expected_confirmations"],
               required_free_scans=estimate["required_free_scans"], hold_s=estimate["hold_s"],
               local_geometry_clearance_m=local_clearance, original_exploration_goal_m=original_goal,
               preserved_original_targets=snap["survey_target_voxels"], onward_path_m=onward,
               onward_distance_m=sum(math.dist(a,b) for a,b in zip(onward, onward[1:])),
               onward_geometry_clearance_m=onward_clearance, remaining_budget_m=budget,
               whole_section_reservation_m=3., onward_budget_after_reservation_m=max(0, budget-3.))
    return row


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    rows = [opportunity(args.run, cp) for cp in range(2, 25)]
    result = dict(offline_only=True, fixed_denominator=1788, target_coordinates_not_hardcoded=True,
                  note="Independent opportunities from actual prior maps, not a stateful detour policy. No new observation or live-flight benefit is established. The live planner currently restricts opportunistic detours to retained verification goals.", rows=rows)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({**{k:v for k,v in result.items() if k != "rows"},
                      "candidates":[r for r in rows if r["candidate_found"]]}, indent=2))
