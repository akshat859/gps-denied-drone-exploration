"""Offline warning screen for exploration views sharing a single free cell."""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import json
import math
from pathlib import Path

from drone_inspection.frontier_3d import remaining_route_budget, unknown_frontiers
from drone_inspection.gps_free_map import CONFLICT_CLEAR_SCANS, LIDAR_OFFSET, VIEW_RANGE_M
from drone_inspection.registered_handoff import ROUTE_BUDGET_M, handoff_files
from gazebo.inspect_frontier_access import distances, viewpoint_model


class RaySupport(set):
    """Record the free cells tested by the first successful sampled ray."""
    def __ge__(self, required):
        success = super().__ge__(required)
        if success:
            self.witness = required
        return success


def dependencies(cell, routes, free, visible):
    # Every indispensable cell must occur on the first successful ray.
    # Re-query without each such cell so alternative rays at the same pose
    # and views from other poses can disprove dependence.
    support = RaySupport(free)
    candidates = None
    for point in routes:
        if candidates is None:
            if not visible(point, {cell}, support):
                continue
            candidates = {c: free - {c} for c in support.witness}
        candidates = {c: reduced for c, reduced in candidates.items()
                      if not visible(point, {cell}, reduced)}
        if not candidates:
            return []
    return sorted(candidates or ())


def warning_cells(m, targets, routes, free, visible):
    history = m['scan_history']
    scans, hits = ({tuple(c): n for c, n in history[key]} for key in ('free', 'returns'))
    rows = []
    for cell in sorted(targets):
        required = dependencies(cell, routes, free, visible)
        if required:
            rows.append(dict(cell=cell, required=required,
                             weak=[c for c in required if scans.get(c, 0) < CONFLICT_CLEAR_SCANS],
                             disputed=[c for c in required if hits.get(c, 0)]))
    return rows


def shared_targets(rows):
    supports = {r['cell']: set(r['weak']) | set(r['disputed']) for r in rows}
    counts = Counter(c for cells in supports.values() for c in cells)
    return {target for target, cells in supports.items() if any(counts[c] > 1 for c in cells)}


def transit_view(m, routes, onward, frontier, free, visible):
    """Swap only the current transit endpoint, preserving both path lengths."""
    path = m['path_m']
    length = sum(map(math.dist, path, path[1:]))
    direct = m['survey_full_route_distance_m']
    original = visible(tuple(path[-1]), frontier, free)
    assigned = set(map(tuple, m['survey_target_voxels']))
    best = None
    for point, distance in routes.items():
        if (point not in onward or abs(distance - length) > 1e-9
                or abs(distance + onward[point] - direct) > 1e-9):
            continue
        seen = visible(point, frontier, free)
        added = seen - original - assigned
        if original <= seen and added and (not best or len(added) > len(best['cells'])):
            best = dict(goal=point, cells=sorted(added), local_m=distance,
                        onward_m=onward[point], extra_m=0.)
    return best


def local_stops(m, request, rows, routes, free, hits, visible):
    if m.get('survey_kind') != 'unknown' or not m['survey_transit']:
        return {}
    available = request['remaining_route_sections']
    if available < 2:
        return {}
    goal = tuple(m['survey_goal_m'])
    direct = m['survey_full_route_distance_m']
    targets = {r['cell'] for r in rows if r['weak'] or r['disputed']}
    targets -= set(map(tuple, m['survey_target_voxels']))
    targets -= visible(tuple(m['path_m'][-1]), targets, free)
    shared = shared_targets(rows)
    local_limit = min(ROUTE_BUDGET_M, remaining_route_budget(
        tuple(m['position_m']), 1, ROUTE_BUDGET_M))
    # Both endpoints are grid centers. Reverse distances use the same
    # symmetric swept and descent constraints and no start connector.
    limit = remaining_route_budget(goal, available - 1, ROUTE_BUDGET_M)
    onward = distances(goal, free, hits, limit, set())
    choices = {'any': [], 'shared': []}
    for p, distance in routes.items():
        if distance > local_limit + 1e-12 or p not in onward:
            continue
        seen = visible(p, targets, free)
        if not seen:
            continue
        extra = distance + onward[p] - direct
        for key, cells in [('any', seen), ('shared', seen & shared)]:
            if cells:
                choices[key].append(dict(goal=p, cells=sorted(cells), local_m=distance,
                                         onward_m=onward[p], extra_m=extra))
    result = {key: min(options, key=lambda c: (-len(c['cells']), c['extra_m'], c['local_m']))
              for key, options in choices.items() if options}
    frontier = {c for c in unknown_frontiers(free, hits) if c[2] >= 0}
    swap = transit_view(m, routes, onward, frontier, free, visible)
    if swap:
        result['transit'] = swap
    return result


def inspect(pair):
    folder, i = pair
    q, snapshot = handoff_files(folder, i)
    request = json.loads(q.read_text())
    if not request.get('propose_route', True) or request['remaining_route_sections'] <= 0:
        return None
    m = json.loads(snapshot.read_text())
    free, hits = (set(map(tuple, m[k])) for k in ('free', 'blocked'))
    free -= hits
    start = tuple(m['position_m'])
    budget = remaining_route_budget(start, request['remaining_route_sections'], ROUTE_BUDGET_M)
    routes = distances(start, free, hits, budget, set(map(tuple, request['visited_goals'])))
    view = viewpoint_model(m, request)

    def visible(goal, cells, grid):
        return view.visible(goal, cells, grid, VIEW_RANGE_M, LIDAR_OFFSET[2])

    targets = {c for c in unknown_frontiers(free, hits) if c[2] >= 0}
    rows = warning_cells(m, targets, routes, free, visible)
    stops = local_stops(m, request, rows, routes, free, hits, visible)
    return dict(flight=folder.as_posix(), checkpoint=i, dependencies=rows,
                shared=sorted(shared_targets(rows)), stops=stops)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('flights', type=Path, nargs='+')
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    pairs = []
    for flight in args.flights:
        files = sorted(flight.glob('handoff_map-*.json'))
        if not files or any(handoff_files(flight, i)[1] != f for i, f in enumerate(files, 1)):
            parser.error(f'Missing snapshots in {flight}')
        pairs.extend((flight, i) for i in range(1, len(files)+1))
    with args.output.open('x') as stream, ProcessPoolExecutor(max_workers=3) as pool:
        for result in pool.map(inspect, pairs):
            if result is not None:
                print(json.dumps(result), file=stream, flush=True)
