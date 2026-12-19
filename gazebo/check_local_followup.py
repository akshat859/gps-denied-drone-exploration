"""Evaluate a local second view after an incomplete verification; no flight."""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gazebo.inspect_verification_options import state_from
from drone_inspection.frontier_3d import plan
from drone_inspection.gps_free_map import ENVELOPE_RADIUS_M
from drone_inspection.lidar_views import SampledLidarView
from drone_inspection.multilevel import read_room
from drone_inspection.planned_leg import FREE_INTERIOR_MARGIN_M
from drone_inspection.px4_pose_trial import heading
from drone_inspection.registered_handoff import leg_envelope_confirmed
from drone_inspection.replay import LIDAR_OFFSET
from drone_inspection.vertical_trial import clearance_bound


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("checkpoint", type=int)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    cp, run = args.checkpoint, args.run
    snap = json.loads((run / f"handoff_map-{cp:02d}.json").read_text())
    previous = json.loads((run / f"handoff_map-{cp - 1:02d}.json").read_text())
    request = json.loads((run / f"handoff_request-{cp:02d}.json").read_text())
    state = state_from(snap)
    free, blocked = (set(map(tuple, snap[k])) for k in ("free", "blocked"))
    targets = set(map(tuple, previous.get("survey_target_voxels", ()))).intersection(blocked)
    yaw = heading(request["poses"][-1][2]) + snap["mapping_heading"][1]
    model = SampledLidarView(yaw, FREE_INTERIOR_MARGIN_M)
    def view(point, cells, traversable, distance, sensor_height):
        return model.verification_visible(point, state.verification_targets(point, cells),
                                          traversable, distance, sensor_height)
    def score(point, cells, distance):
        return state.verification_plan(cells, distance)["score"]
    outcome, path = plan(tuple(snap["position_m"]), free, blocked, 3., ENVELOPE_RADIUS_M,
                         view_range_m=5., sensor_height_m=LIDAR_OFFSET[2], view_model=view,
                         revisit_visible=True, require_clear_descent=True,
                         excluded_goals=set(map(tuple, request["visited_goals"])),
                         observation_targets=targets, observation_score=score)
    result = dict(scoring_only=True, checkpoint=cp, unresolved_previous_targets=sorted(targets),
                  recorded_next_goal=snap.get("survey_goal_m"), recorded_next_kind=snap.get("survey_kind"),
                  outcome=outcome, candidate_path_m=path)
    if path:
        import math
        distance = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
        visible = view(path[-1], targets, free - blocked, 5., LIDAR_OFFSET[2])
        room, obstacles = read_room(Path("gazebo/worlds/partitioned_inspection.sdf"))
        result.update(estimate=state.verification_plan(visible, distance), distance_m=distance,
                      map_clear=leg_envelope_confirmed(path, free),
                      independent_clearance_m=clearance_bound(path, room, obstacles))
        assert result["map_clear"] and result["independent_clearance_m"] >= .15
    args.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))
