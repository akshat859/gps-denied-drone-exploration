"""Check nearby exploration forecasts against their saved map and the evaluation room."""
import argparse
import json
import math
from pathlib import Path

from drone_inspection.frontier_3d import plan, remaining_route_budget, unknown_frontiers
from drone_inspection.gps_free_map import (
    ENVELOPE_RADIUS_M, LIDAR_OFFSET, VERIFICATION_TRAVEL_S_PER_M, VIEW_RANGE_M,
)
from drone_inspection.multilevel import free_voxels, read_room
from drone_inspection.registered_handoff import ROUTE_BUDGET_M, handoff_files, leg_envelope_confirmed
from drone_inspection.vertical_trial import clearance_bound
from gazebo.inspect_frontier_access import viewpoint_model


def length(path):
    return sum(map(math.dist, path, path[1:]))


def audit(m, request, room, obstacles, reference):
    free, hits = (set(map(tuple, m[k])) for k in ('free', 'blocked'))
    grid = free - hits
    start = tuple(m['position_m'])
    goal = tuple(m['survey_goal_m'])
    first = tuple(map(tuple, m['path_m']))
    available = request['remaining_route_sections']
    budget = remaining_route_budget(start, available, ROUTE_BUDGET_M)
    if (m['survey_kind'] != 'unknown' or not m['survey_transit'] or m['survey_goal_retained']
            or not first or first[0] != start or first[-1] in set(map(tuple, request['visited_goals']))
            or length(first) > ROUTE_BUDGET_M + 1e-9
            or not math.isclose(m['survey_goal_budget_m'], budget)):
        raise ValueError('Invalid nearby decision')
    targets = {c for c in unknown_frontiers(free, hits) if c[2] >= 0}
    model = viewpoint_model(m, request)

    def view(point):
        return model.visible(point, targets, grid, VIEW_RANGE_M, LIDAR_OFFSET[2])

    def reconstruct(a, b):
        _, route = plan(a, free, hits, budget, ENVELOPE_RADIUS_M, target_goal=b,
                        require_clear_descent=True)
        if not route:
            raise ValueError('Missing route')
        return route

    def check(leg):
        rest = reconstruct(leg[-1], goal)
        clearance = min(clearance_bound(path, room, obstacles) for path in (leg, rest))
        if clearance < .15 or not all(leg_envelope_confirmed(p, grid) for p in (leg, rest)):
            raise ValueError('Unsafe leg or onward route')
        cells = view(leg[-1])
        count = 1
        distance = 0.
        for a, b in zip(rest, rest[1:]):
            distance += math.dist(a, b)
            if distance >= remaining_route_budget(leg[-1], 1, ROUTE_BUDGET_M) or b == goal:
                cells.update(view(b))
                distance = 0.
                count += 1
        travel = length(leg) + length(rest)
        if count > available or travel > budget + 1e-9:
            raise ValueError('Mission budget exceeded')
        rate = len(cells) / (VERIFICATION_TRAVEL_S_PER_M * travel + 4 * count)
        return cells, travel, count, rate, clearance

    old = reconstruct(start, tuple(m['survey_direct_waypoint_m']))
    baseline, direct, n, rate, _ = check(old)
    proposed, travel, k, new_rate, clearance = check(first)
    if (n <= 2 or k > n + 1 or len(proposed) <= len(baseline) or new_rate <= rate
            or 2 * len(view(first[-1])) < len(view(goal))
            or not math.isclose(direct, m['survey_direct_distance_m'])
            or not math.isclose(travel, m['survey_full_route_distance_m'])
            or (n, k) != (m['survey_direct_sections'], m['survey_nearby_sections'])
            or (len(baseline), len(proposed)) != (m['survey_direct_gain'], m['survey_nearby_gain'])
            or proposed - baseline != set(map(tuple, m['survey_added_frontiers']))
            or baseline - proposed != set(map(tuple, m['survey_lost_frontiers']))):
        raise ValueError('Inconsistent forecast')
    return dict(direct_m=direct, via_m=travel, direct_sections=n, via_sections=k,
                direct_gain=len(baseline), via_gain=len(proposed), clearance_m=clearance,
                added_reference=sorted((proposed - baseline) & reference),
                lost_reference=sorted((baseline - proposed) & reference))


def follow_up(maps, handoff, groups):
    """Track forecast differences on a completed leg and subsequent recorded maps."""
    current, *later = maps
    if (not later or handoff['outcome'] != 'completed'
            or handoff['handoff_ns'] != current['time_ns']
            or not handoff['segments']
            or handoff['segments'][-1]['target_enu_m'] != current['path_m'][-1]
            or any(a['time_ns'] >= b['time_ns'] for a, b in zip(maps, later))):
        raise ValueError('Expected a matching completed waypoint and later maps')
    free = [set(map(tuple, m['free'])) for m in later]
    result = {}
    for name, cells in groups.items():
        targets = set(map(tuple, cells))
        if targets.intersection(map(tuple, current['free'])):
            raise ValueError('Forecast includes previously confirmed cells')
        result[name] = dict(next_free=sorted(targets & free[0]),
                            last_free=sorted(targets & free[-1]),
                            continuously_free=sorted(targets.intersection(*free)))
    return result


def inspect(root, leg_report=None):
    room, obstacles = read_room(Path('gazebo/worlds/partitioned_inspection.sdf'))
    reference = free_voxels(room, obstacles)
    files = sorted(root.rglob('handoff_map-*.json'))
    if not files:
        raise ValueError('No saved maps')
    if leg_report:
        expected = [root / f'handoff_map-{i:02}.json' for i in range(1, len(files) + 1)]
        if files != expected or not (root / 'handoff_request-01.json').exists():
            raise ValueError('Follow-up requires a single uninterrupted captured flight')
        legs = json.loads(leg_report.read_text())['registered_sortie']['handoffs']
    for file in files:
        snapshot = json.loads(file.read_text())
        if 'survey_direct_waypoint_m' not in snapshot:
            continue
        i = int(file.stem.split('-')[-1])
        folder = file.parent.relative_to(root)
        source = file.parent if (file.parent/'handoff_request-01.json').exists() else Path('output/gazebo')/folder
        request = json.loads(handoff_files(source, i)[0].read_text())
        result = audit(snapshot, request, room, obstacles, reference)
        if leg_report:
            if i > len(legs) or legs[i-1]['snapshot_file'] != file.name:
                raise ValueError('Unmatched handoff')
            maps = [snapshot] + [json.loads(p.read_text()) for p in files[i:]]
            result['follow_up'] = follow_up(maps, legs[i-1], {
                'added': result['added_reference'], 'lost': result['lost_reference']})
        yield dict(run=folder.as_posix(), checkpoint=i, **result)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path, help='Replay root or captured flight folder')
    parser.add_argument('--leg-report', type=Path, help='Check subsequent maps against scored flight legs')
    args = parser.parse_args()
    for record in inspect(args.root, args.leg_report):
        print(json.dumps(record))
