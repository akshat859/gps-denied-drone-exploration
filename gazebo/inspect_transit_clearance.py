"""Replay shorter transit stops using only the map available at route selection."""
import argparse
import json
import math
from pathlib import Path

from drone_inspection.frontier_3d import CELL_SIZE_M, plan, remaining_route_budget, swept_cells
from drone_inspection.gps_free_map import ENVELOPE_RADIUS_M, LIDAR_OFFSET, VIEW_RANGE_M
from drone_inspection.registered_handoff import ROUTE_BUDGET_M, handoff_files, leg_envelope_confirmed
from gazebo.inspect_frontier_access import viewpoint_model
from gazebo.nearby_exploration import forecast, path_length


def avoiding_route(first, goal, grid, excluded, budget, stride, visible):
    """Exclude formerly disputed endpoint cells from both legs, including descent."""
    allowed = grid - excluded
    if not excluded or not leg_envelope_confirmed(first, allowed):
        return None
    _, rest = plan(first[-1], grid, excluded, budget, ENVELOPE_RADIUS_M,
                   target_goal=goal, require_clear_descent=True)
    if not rest or not leg_envelope_confirmed(rest, allowed):
        return None
    predicted, travel, sections, _ = forecast(first, rest, stride, visible)
    return dict(onward=rest, travel_m=travel, sections=sections, trip_targets=sorted(predicted))


def candidates(snapshot, request):
    if not snapshot.get('survey_transit') or snapshot.get('survey_kind') != 'unknown':
        return
    route = tuple(map(tuple, snapshot['candidate_waypoints_m']))
    if not route or not snapshot['path_m'] or list(route[-1]) != snapshot['path_m'][-1]:
        raise ValueError('Expected a complete transit section')
    free, blocked = (set(map(tuple, snapshot[k])) for k in ('free', 'blocked'))
    grid = free - blocked
    conflicts = {tuple(c) for c, n in snapshot['scan_history']['returns'] if n > 1} & grid
    excluded = swept_cells(route[-1], route[-1], ENVELOPE_RADIUS_M) & conflicts
    goal = tuple(snapshot['survey_goal_m'])
    targets = set(map(tuple, snapshot['survey_target_voxels']))
    model = viewpoint_model(snapshot, request)
    remaining = request['remaining_route_sections'] - 1
    stride = math.floor(ROUTE_BUDGET_M / CELL_SIZE_M) - 1
    visited = set(map(tuple, request['visited_goals']))

    def visible(point):
        return model.visible(point, targets, grid, VIEW_RANGE_M, LIDAR_OFFSET[2])

    for i in range(len(route) - 1, 0, -1):
        point = route[i]
        first = route[:i+1]
        distance = path_length(first)
        if (distance < CELL_SIZE_M or distance > ROUTE_BUDGET_M + 1e-9
                or remaining < 1 or not leg_envelope_confirmed(first, grid)):
            continue
        budget = min(remaining_route_budget(point, remaining, ROUTE_BUDGET_M),
                     snapshot['survey_goal_budget_m'] - distance)
        _, rest = plan(point, free, blocked, budget, ENVELOPE_RADIUS_M,
                       target_goal=goal, require_clear_descent=True)
        if not rest or not leg_envelope_confirmed(rest, grid):
            continue
        cells = swept_cells(point, point, ENVELOPE_RADIUS_M)
        predicted, travel, sections, _ = forecast(first, rest, stride, visible)
        if sections > remaining + 1 or travel > snapshot['survey_goal_budget_m'] + 1e-9:
            continue
        onward = set().union(*(swept_cells(a, b, ENVELOPE_RADIUS_M) for a, b in zip(rest, rest[1:])))
        alternative = avoiding_route(first, goal, grid, excluded, budget, stride, visible)
        if alternative and (alternative['sections'] > remaining + 1
                            or alternative['travel_m'] > snapshot['survey_goal_budget_m'] + 1e-9):
            alternative = None
        yield dict(point=point, original=i == len(route)-1, visited=point in visited,
                   avoiding_original_conflicts=alternative,
                   prior_conflicts=sorted(cells & conflicts), onward_conflicts=sorted(onward & conflicts),
                   visible_targets=sorted(visible(point)), trip_targets=sorted(predicted),
                   travel_m=travel, sections=sections)


def inspect(run, checkpoint):
    request, snapshot = handoff_files(run, checkpoint)
    proposals = list(candidates(json.loads(snapshot.read_text()), json.loads(request.read_text())))
    if not proposals or not proposals[0]['original']:
        raise ValueError('No reproducible transit route')
    return proposals


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('checkpoint', type=int)
    args = parser.parse_args()
    print(json.dumps(inspect(args.run, args.checkpoint), indent=2))
