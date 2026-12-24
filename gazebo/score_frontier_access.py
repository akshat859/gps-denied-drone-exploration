"""Independently score stored exploration alternatives against the reference room."""
import argparse
import json
import math
from pathlib import Path

from drone_inspection.frontier_3d import plan, remaining_route_budget
from drone_inspection.gps_free_map import ENVELOPE_RADIUS_M, LIDAR_OFFSET, VIEW_RANGE_M
from drone_inspection.multilevel import free_voxels, read_room
from drone_inspection.registered_handoff import ROUTE_BUDGET_M, handoff_files, leg_envelope_confirmed
from drone_inspection.vertical_trial import clearance_bound
from gazebo.inspect_frontier_access import distances, viewpoint_model


def lost_views(flight, before, after):
    """Remove one newly lost free cell at a time, holding old endpoints and rays fixed."""
    if after['checkpoint'] != before['checkpoint'] + 1:
        raise ValueError('Expected consecutive decisions')
    targets = {tuple(r['cell']) for r in after['cells'] if not r['reachable']}
    targets &= {tuple(r['cell']) for r in before['cells'] if r['within_budget']}
    if not targets:
        return []
    request, snapshot = handoff_files(flight, before['checkpoint'])
    _, following = handoff_files(flight, after['checkpoint'])
    data = json.loads(request.read_text())
    m = json.loads(snapshot.read_text())
    free, hits = (set(map(tuple, m[k])) for k in ('free', 'blocked'))
    removed = free - hits - set(map(tuple, json.loads(following.read_text())['free']))
    routes = distances(tuple(m['position_m']), free, hits, before['limit_m'],
                       set(map(tuple, data['visited_goals'])))
    model = viewpoint_model(m, data)
    rows = []
    for cell in sorted(targets):
        def visible(p, traversable):
            return model.visible(p, {cell}, traversable, VIEW_RANGE_M, LIDAR_OFFSET[2])

        endpoints = [p for p in routes if visible(p, free - hits)]
        if not endpoints:
            raise ValueError('Recorded visibility could not be reproduced')
        blockers = []
        for lost in sorted(removed):
            reduced = (free - hits) - {lost}
            if not any(visible(p, reduced) for p in endpoints):
                blockers.append(lost)
        rows.append(dict(checkpoint=before['checkpoint'], cell=cell, views=len(endpoints),
                         single_cell_blockers=blockers))
    return rows


def sections(start, distance, available):
    """Count conservative sections with a connector only on the first leg."""
    for count in range(1, available + 1):
        if remaining_route_budget(start, count, ROUTE_BUDGET_M) + 1e-9 >= distance:
            return count
    return None


def score(flight, record, room, obstacles, reference):
    request, snapshot = handoff_files(flight, record['checkpoint'])
    available = json.loads(request.read_text())['remaining_route_sections']
    m = json.loads(snapshot.read_text())
    if (m['survey_goal_m'] != record['goal']
            or not math.isclose(m['survey_full_route_distance_m'], record['direct_m'])):
        raise ValueError('Recorded goal does not match flight')
    free, hits = (set(map(tuple, m[k])) for k in ('free', 'blocked'))
    choice = record['alternative']
    point = tuple(choice['goal'])
    start = tuple(m['position_m'])
    original = tuple(record['goal'])

    def check(a, b, distance):
        _, path = plan(a, free, hits, distance + 1e-9, ENVELOPE_RADIUS_M,
                       target_goal=b, require_clear_descent=True)
        if (not path or not leg_envelope_confirmed(path, free - hits)
                or not math.isclose(sum(map(math.dist, path, path[1:])), distance)):
            raise ValueError('Route does not match the recorded distance and map')
        return clearance_bound(path, room, obstacles)

    direct = sections(start, record['direct_m'], available)
    first = sections(start, choice['distance_m'], available)
    if direct is None or first is None:
        raise ValueError('Goal outside mission budget')
    clearance = check(start, point, choice['distance_m'])
    onward = choice['onward_m']
    after = None
    if onward is not None:
        clearance = min(clearance, check(point, original, onward))
        after = sections(point, onward, available - first)
    return dict(checkpoint=record['checkpoint'], available=available, direct_sections=direct,
                first_sections=first, via_sections=None if after is None else first + after,
                minimum_extra_clearance_m=clearance, clearance_passed=clearance >= .15,
                original_reference_targets=len(reference & set(map(tuple, m['survey_target_voxels']))),
                alternative_reference_targets=len(reference & set(map(tuple, choice['visible']))))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('flight', type=Path)
    parser.add_argument('records', type=Path)
    parser.add_argument('--lost-views', action='store_true')
    args = parser.parse_args()
    records = list(map(json.loads, args.records.read_text().splitlines()))
    if args.lost_views:
        for before, after in zip(records, records[1:]):
            for row in lost_views(args.flight, before, after):
                print(json.dumps(row))
        raise SystemExit
    room, obstacles = read_room(Path('gazebo/worlds/partitioned_inspection.sdf'))
    reference = free_voxels(room, obstacles)
    for row in records:
        if 'alternative' in row:
            print(json.dumps(score(args.flight, row, room, obstacles, reference)))
