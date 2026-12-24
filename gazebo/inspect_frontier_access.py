"""Trace exploration opportunities from individual recorded maps, without reference geometry."""
import argparse
import json
import math
from pathlib import Path

from drone_inspection.frontier_3d import plan, remaining_route_budget, unknown_frontiers
from drone_inspection.gps_free_map import ENVELOPE_RADIUS_M, LIDAR_OFFSET, VIEW_RANGE_M
from drone_inspection.lidar_views import SampledLidarView
from drone_inspection.registered_handoff import (
    FREE_INTERIOR_MARGIN_M, ROUTE_BUDGET_M, handoff_files, heading,
)
from gazebo.inspect_verification_budget import distances


def opportunities(targets, routes, excluded, limit, predict):
    """Distinguish absent sight lines from exclusions and route limits."""
    cells = {cell: dict(cell=cell, reachable=0, unvisited=0, within_budget=0,
                        nearest_m=None, best=None) for cell in sorted(targets)}
    views = []
    for goal, distance in routes.items():
        visible = predict(goal, targets)
        if visible and goal not in excluded and distance <= limit + 1e-12:
            views.append(dict(goal=goal, gain=len(visible), distance_m=distance))
        for cell in visible:
            entry = cells[cell]
            entry['reachable'] += 1
            if goal in excluded:
                continue
            entry['unvisited'] += 1
            if entry['nearest_m'] is None or distance < entry['nearest_m']:
                entry['nearest_m'] = distance
            if distance > limit + 1e-12:
                continue
            entry['within_budget'] += 1
            best = entry['best']
            if best is None or (len(visible), -distance) > (best['gain'], -best['distance_m']):
                entry['best'] = dict(goal=goal, gain=len(visible), distance_m=distance)
    return list(cells.values()), views


def alternative(views, goal, direct, gain):
    """Compare new exploration goals to a shorter view giving up at most one target."""
    if gain < 2:
        return None
    candidates = (v for v in views if v['goal'] != goal and v['gain'] >= gain - 1
                  and v['distance_m'] < direct - 1e-9)
    return min(candidates, key=lambda v: (v['distance_m'], -v['gain']), default=None)


def viewpoint_model(m, request):
    yaw = heading(request['poses'][-1][2]) + (m['mapping_heading'] or (0, 0))[1]
    return SampledLidarView(yaw, FREE_INTERIOR_MARGIN_M,
                            available_channels=m['view_available_channels'])


def analyze(m, request):
    free, hits = (set(map(tuple, m[k])) for k in ('free', 'blocked'))
    start = tuple(m['position_m'])
    limit = remaining_route_budget(start, request['remaining_route_sections'], ROUTE_BUDGET_M)
    excluded = set(map(tuple, request['visited_goals']))
    targets = {c for c in unknown_frontiers(free, hits) if c[2] >= 0}
    view = viewpoint_model(m, request)
    routes = distances(start, free, hits, math.inf, set())
    traversable = free - hits

    def predict(goal, cells):
        return view.visible(goal, cells, traversable, VIEW_RANGE_M, LIDAR_OFFSET[2])

    rows, views = opportunities(targets, routes, excluded, limit, predict)
    selected = set(map(tuple, m.get('survey_target_voxels', [])))
    for row in rows:
        row['selected'] = row['cell'] in selected
    result = dict(limit_m=limit, endpoints=len(routes), cells=rows)
    if m.get('survey_kind') == 'unknown' and not m['survey_goal_retained']:
        goal = tuple(m['survey_goal_m'])
        direct = m['survey_full_route_distance_m']
        result.update(goal=goal, direct_m=direct, gain=len(selected))
        choice = alternative(views, goal, direct, len(selected))
        if choice:
            point = choice['goal']
            seen = predict(point, targets)
            _, onward = plan(point, free, hits, math.inf, ENVELOPE_RADIUS_M,
                             require_clear_descent=True, target_goal=goal)
            distance = sum(map(math.dist, onward, onward[1:])) if onward else None
            result['alternative'] = dict(choice, visible=sorted(seen),
                                         overlap=len(seen & selected), onward_m=distance)
    return result


def inspect(folder):
    files = sorted(folder.glob('handoff_map-*.json'))
    if not files:
        raise ValueError(f'No map snapshots in {folder}')
    for i, file in enumerate(files, 1):
        request, snapshot = handoff_files(folder, i)
        if file != snapshot:
            raise ValueError(f'Missing {snapshot}')
        data = json.loads(request.read_text())
        if data['remaining_route_sections'] > 0 and data.get('propose_route', True):
            yield dict(checkpoint=i, **analyze(json.loads(snapshot.read_text()), data))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('flight', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    with args.output.open('x') as stream:
        for row in inspect(args.flight):
            print(json.dumps(row), file=stream, flush=True)
