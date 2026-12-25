"""Isolate the nearby half-gain screen on recorded direct-route decisions."""
import argparse
import json
import math
from pathlib import Path

from drone_inspection.frontier_3d import CELL_SIZE_M, plan, remaining_route_budget, unknown_frontiers
from drone_inspection.gps_free_map import ENVELOPE_RADIUS_M, LIDAR_OFFSET, VIEW_RANGE_M
from drone_inspection.multilevel import free_voxels, read_room
from drone_inspection.registered_handoff import ROUTE_BUDGET_M, handoff_files, leg_envelope_confirmed
from drone_inspection.vertical_trial import clearance_bound
from gazebo.inspect_frontier_access import viewpoint_model
from gazebo.nearby_exploration import forecast


def compare(m, request):
    """Return a decision and its paths without consulting evaluation geometry."""
    if (m.get('survey_kind') != 'unknown' or not m.get('survey_transit')
            or m.get('survey_goal_retained') or m.get('survey_resume')):
        return
    if 'survey_direct_waypoint_m' in m:
        raise ValueError('Expected a recorded direct route')
    start, goal = tuple(m['position_m']), tuple(m['survey_goal_m'])
    distance = m['survey_full_route_distance_m']
    if distance <= remaining_route_budget(start, 2, ROUTE_BUDGET_M):
        return
    free, hits = (set(map(tuple, m[k])) for k in ('free', 'blocked'))
    grid = free - hits
    targets = {c for c in unknown_frontiers(free, hits) if c[2] >= 0}
    model = viewpoint_model(m, request)

    def visible(p):
        return model.visible(p, targets, grid, VIEW_RANGE_M, LIDAR_OFFSET[2])

    limit = min(ROUTE_BUDGET_M, remaining_route_budget(start, 1, ROUTE_BUDGET_M))
    direct = tuple(map(tuple, m['path_m']))
    _, local = plan(start, free, hits, limit, ENVELOPE_RADIUS_M, view_range_m=VIEW_RANGE_M,
                    sensor_height_m=LIDAR_OFFSET[2], view_model=model.visible,
                    require_clear_descent=True, revisit_visible=True, observation_targets=targets,
                    excluded_goals=set(map(tuple, request['visited_goals'])))
    if not local or local[-1] == direct[-1]:
        return
    budget = m['survey_goal_budget_m']
    steps = math.floor(ROUTE_BUDGET_M / CELL_SIZE_M) - 1
    paths, scores = [], []
    for leg in (direct, local):
        _, rest = plan(leg[-1], free, hits, budget - limit, ENVELOPE_RADIUS_M,
                       target_goal=goal, require_clear_descent=True)
        if not rest:
            return
        paths.extend((leg, rest))
        scores.append(forecast(leg, rest, steps, visible))
    old, old_m, n, rate = scores[0]
    new, new_m, k, new_rate = scores[1]
    if (not math.isclose(old_m, distance) or k > n + 1 or new_m > budget + 1e-9
            or len(new) <= len(old) or new_rate <= rate):
        return
    if k > request['remaining_route_sections'] or not all(
            leg_envelope_confirmed(path, grid) for path in paths):
        raise ValueError('Section budget or measured envelope failed')
    near, far = len(visible(local[-1])), len(visible(goal))
    return (dict(screened=2 * near < far, near=near, far=far, gain=[len(old), len(new)],
                 travel_m=[old_m, new_m], sections=[n, k], rate=[rate, new_rate]),
            paths, new - old, old - new)


def inspect(run, room, obstacles, reference, replay_root=None):
    count = len(list(run.glob('handoff_map-*.json')))
    if not count:
        raise ValueError(f'No recorded maps in {run}')
    final = json.loads(handoff_files(run, count)[1].read_text())
    missing = reference - set(map(tuple, final['free']))
    for i in range(1, count + 1):
        request, snapshot = handoff_files(run, i)
        if replay_root:
            snapshot = replay_root / snapshot.resolve().relative_to(Path('output/gazebo').resolve())
        recorded = json.loads(snapshot.read_text())
        if 'survey_direct_waypoint_m' in recorded:
            continue  # Already substituted. The direct route is no longer in path_m.
        result = compare(recorded, json.loads(request.read_text()))
        if result:
            row, paths, added, lost = result
            clearance = min(clearance_bound(p, room, obstacles) for p in paths)
            if clearance < .15:
                raise ValueError('Reference clearance failed')
            yield dict(run=str(run), snapshot=str(snapshot), decision=i, **row, clearance_m=clearance,
                       added_reference=sorted(added & reference), lost_reference=sorted(lost & reference),
                       added_missing=sorted(added & missing), lost_missing=sorted(lost & missing))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--replay-root', type=Path, help='Read rebuilt maps for runs under output/gazebo')
    parser.add_argument('runs', nargs='+', type=Path)
    args = parser.parse_args()
    room, obstacles = read_room(Path('gazebo/worlds/partitioned_inspection.sdf'))
    reference = free_voxels(room, obstacles)
    for run in args.runs:
        for row in inspect(run, room, obstacles, reference, args.replay_root):
            print(json.dumps(row), flush=True)
