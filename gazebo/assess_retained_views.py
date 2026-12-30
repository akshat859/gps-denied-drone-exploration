"""Replay one-section alternatives to retained two-section exploration goals."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path

from drone_inspection.frontier_3d import remaining_route_budget, unknown_frontiers
from drone_inspection.gps_free_map import LIDAR_OFFSET, VIEW_RANGE_M
from drone_inspection.multilevel import free_voxels, read_room
from drone_inspection.registered_handoff import (
    ROUTE_BUDGET_M, handoff_files, leg_envelope_confirmed, route_segments,
)
from drone_inspection.vertical_trial import clearance_bound
from gazebo.assess_target_order import passage
from gazebo.inspect_frontier_access import distances, viewpoint_model
from gazebo.late_views import route


def eligible(snapshot, sections):
    if (sections < 2 or snapshot.get('survey_kind') != 'unknown'
            or not snapshot.get('survey_goal_retained') or not snapshot.get('survey_transit')
            or snapshot.get('survey_resume') or not snapshot.get('path_m')):
        return False
    distance = snapshot['survey_full_route_distance_m']
    return ROUTE_BUDGET_M < distance <= remaining_route_budget(
        snapshot['position_m'], 2, ROUTE_BUDGET_M) + 1e-9


def choose(snapshot, request):
    """Keep the retained targets at rest and check displaced views in motion."""
    start = tuple(snapshot['position_m'])
    goal = tuple(snapshot['survey_goal_m'])
    waypoint = tuple(snapshot['path_m'][-1])
    selected = set(map(tuple, snapshot['survey_target_voxels']))
    free, hits = (set(map(tuple, snapshot[k])) for k in ('free', 'blocked'))
    grid = free - hits
    targets = {c for c in unknown_frontiers(free, hits) if c[2] >= 0}
    if not selected or not selected <= targets:
        return None
    model = viewpoint_model(snapshot, request)

    def visible(point, cells):
        return model.visible(point, cells, grid, VIEW_RANGE_M, LIDAR_OFFSET[2])

    previous = selected | visible(goal, targets) | visible(waypoint, targets)
    excluded = set(map(tuple, request['visited_goals']))
    limit = remaining_route_budget(start, 1, ROUTE_BUDGET_M)
    choices = []
    for point, distance in distances(start, free, hits, limit, excluded).items():
        seen = visible(point, targets)
        if not selected <= seen or not seen - previous:
            continue
        path = route_segments(route(start, point, free, hits, limit))
        if not path or not leg_envelope_confirmed(path, grid):
            continue
        if not math.isclose(distance, sum(map(math.dist, path, path[1:]))):
            raise ValueError('Route reconstruction mismatch')
        passing = []
        for cell in sorted(previous - seen):
            result = passage(path, lambda p: visible(p, {cell}))
            if not result['minimum_count']:
                break
            passing.append(dict(cell=cell, **result))
        else:
            choices.append(dict(point=point, path=path, distance_m=distance,
                                original_m=snapshot['survey_full_route_distance_m'],
                                retained=sorted(selected), passing=passing,
                                added=sorted(seen - previous)))
    return min(choices, key=lambda c: (-len(c['added']), len(c['passing']),
                                       c['distance_m'], c['point']), default=None)


def followup(start, snapshot, request, missed):
    """Score only. Hold the recorded next map fixed while changing the origin."""
    free, hits = (set(map(tuple, snapshot[k])) for k in ('free', 'blocked'))
    targets = missed & unknown_frontiers(free, hits)
    grid = free - hits
    model = viewpoint_model(snapshot, request)
    limit = remaining_route_budget(start, 1, ROUTE_BUDGET_M)
    excluded = set(map(tuple, request['visited_goals']))
    views = []
    for point, distance in distances(start, free, hits, limit, excluded).items():
        seen = model.visible(point, targets, grid, VIEW_RANGE_M, LIDAR_OFFSET[2])
        if seen:
            views.append(dict(point=point, visible=sorted(seen), distance_m=distance))
    return sorted(views, key=lambda v: (-len(v['visible']), v['distance_m'], v['point']))


def evaluate(run, room, obstacles, reference):
    files = sorted(run.glob('handoff_map-*.json'))
    if not files or files != [handoff_files(run, i)[1] for i in range(1, len(files)+1)]:
        raise ValueError(f'Incomplete map series in {run}')
    counts = Counter(checkpoints=len(files))
    changes = []
    final = json.loads(files[-1].read_text())
    missed = reference - set(map(tuple, final['free'])) - set(map(tuple, final['blocked']))
    for i, file in enumerate(files, 1):
        snapshot = json.loads(file.read_text())
        if not snapshot.get('survey_goal_retained'):
            continue
        request = json.loads(handoff_files(run, i)[0].read_text())
        if not request.get('propose_route', True) or not eligible(snapshot, request['remaining_route_sections']):
            continue
        counts['eligible'] += 1
        candidate = choose(snapshot, request)
        if not candidate:
            continue
        # Score independently. Neither the reference nor later maps guide selection.
        clearance = clearance_bound(candidate['path'], room, obstacles)
        candidate.update(checkpoint=i, clearance_m=clearance, clearance_passed=clearance >= .15,
                         added_reference=sorted(reference.intersection(candidate['added'])))
        if i < len(files):
            later = json.loads(files[i].read_text())
            grid = set(map(tuple, later['free'])) - set(map(tuple, later['blocked']))
            next_request = json.loads(handoff_files(run, i+1)[0].read_text())
            candidate.update(next_map_clear=leg_envelope_confirmed(candidate['path'], grid),
                             original_next_free=sorted(grid.intersection(candidate['added'])),
                             from_shortcut=followup(candidate['point'], later, next_request, missed),
                             from_recorded=followup(tuple(later['position_m']), later, next_request, missed))
        counts['alternatives'] += 1
        changes.append(candidate)
    return dict(run=str(run), counts=counts, changes=changes)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', nargs='+', type=Path)
    args = parser.parse_args()
    room, obstacles = read_room(Path('gazebo/worlds/partitioned_inspection.sdf'))
    reference = free_voxels(room, obstacles)
    for run in args.runs:
        print(json.dumps(evaluate(run, room, obstacles, reference)), flush=True)
