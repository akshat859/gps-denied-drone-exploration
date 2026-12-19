"""Compare local and retained verification proposals on recorded maps; no flight."""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from drone_inspection.gps_free_map import ReplayState, ENVELOPE_RADIUS_M
from drone_inspection.frontier_3d import plan_survey
from drone_inspection.lidar_views import SampledLidarView
from drone_inspection.px4_pose_trial import heading
from drone_inspection.replay import LIDAR_OFFSET
from drone_inspection.planned_leg import FREE_INTERIOR_MARGIN_M


def state_from(snapshot):
    state = ReplayState()
    for name, values in snapshot["scan_history"].items():
        getattr(state.history, name).update({tuple(c): n for c, n in values})
    recovery = snapshot["reconfirmation"]
    for source, target in (("clear_scans", "clear_scans"), ("firm_clear_scans", "firm_clear_scans"),
                           ("origins", "free_origins"), ("firm_origins", "firm_free_origins")):
        getattr(state, target).update({tuple(c): tuple(n) if isinstance(n, list) else n
                                      for c, n in recovery[source]})
    state.diverse_free.update(map(tuple, recovery["diverse"]))
    state.firm_diverse_free.update(map(tuple, recovery["firm_diverse"]))
    for c, options, n in snapshot["pending_wall_returns"]:
        state.wall_returns[tuple(c), tuple(tuple((a, s, tuple(t)) for a, s, t in ray) for ray in options)] = n
    for c, faces, n in snapshot["pending_grazing_returns"]:
        state.grazing_returns[tuple(c), tuple(map(tuple, faces))] = n
    return state


def main():
    run = Path("output/gazebo/lidar-east-wall-surface-seams")
    rows = []
    for cp in (14, 15, 16, 17, 21, 25):
        snap = json.loads((run / f"handoff_map-{cp:02d}.json").read_text())
        request = json.loads((run / f"handoff_request-{cp:02d}.json").read_text())
        state = state_from(snap)
        free, blocked = (set(map(tuple, snap[k])) for k in ("free", "blocked"))
        conflicts = {c for c in blocked if state.history.free[c] >= 3}
        yaw = heading(request["poses"][-1][2]) + snap["mapping_heading"][1]
        model = SampledLidarView(yaw, FREE_INTERIOR_MARGIN_M)
        def view(point, targets, traversable, r, h):
            return model.verification_visible(point, state.verification_targets(point, targets), traversable, r, h)
        def score(point, targets, distance):
            return state.verification_plan(targets, distance)["score"]
        options = []
        for budget in (3., 6., snap.get("survey_goal_budget_m") or 0.):
            outcome, path, survey = plan_survey(tuple(snap["position_m"]), free, blocked, 3., ENVELOPE_RADIUS_M,
                view_range_m=5., sensor_height_m=LIDAR_OFFSET[2], view_model=model.visible,
                reobserve=conflicts, prefer_conflicts=True, max_goal_distance_m=budget,
                verification_view_model=view, verification_score=score,
                excluded_goals=set(map(tuple, request["visited_goals"])))
            if survey.get("survey_kind") == "conflicts":
                survey["estimate"] = state.verification_plan(map(tuple, survey["survey_target_voxels"]),
                                                           survey["survey_full_route_distance_m"])
            options.append(dict(budget=budget, outcome=outcome, survey=survey))
        rows.append(dict(checkpoint=cp, recorded_goal=snap.get("survey_goal_m"), options=options))
        print(json.dumps(rows[-1]), flush=True)
    target = Path("output/gazebo/remaining-surface-audit/verification-options.json")
    target.write_text(json.dumps(rows, indent=2) + "\n")


if __name__ == "__main__":
    main()
