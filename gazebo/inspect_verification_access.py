"""Offline ray audit. A disputed cell never enters the planner's free set."""
import argparse
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path

from drone_inspection.frontier_3d import remaining_route_budget, unknown_frontiers
from drone_inspection.gps_free_map import LIDAR_OFFSET, VIEW_RANGE_M
from drone_inspection.registered_handoff import ROUTE_BUDGET_M, handoff_files
from gazebo.inspect_frontier_access import distances, viewpoint_model
from gazebo.inspect_verification_retention import observations


class RayAudit(set):
    """Observe rejected rays without changing the sampled view's answer."""
    def __init__(self, free):
        super().__init__(free)
        self.single = set()

    def __ge__(self, required):
        missing = required - self
        if len(missing) == 1:
            self.single.update(missing)
        if not missing:
            self.witness = required
        return not missing


def audit_views(frontiers, routes, free, disputes, cleared, visible):
    grid = RayAudit(free)
    openings = defaultdict(dict)
    dependencies = defaultdict(dict)
    for target in sorted(frontiers):
        blocked_by = defaultdict(int)
        count = 0
        required = set(cleared)
        for point in routes:
            grid.single.clear()
            if visible(point, {target}, grid):
                count += 1
                required.intersection_update(grid.witness)
                # Another ray from this endpoint might avoid the same cell.
                required = {c for c in required if not visible(point, {target}, free - {c})}
                if not required:
                    break
            elif not count:
                for c in grid.single & disputes:
                    blocked_by[c] += 1
        if count:
            for c in required:
                dependencies[c][target] = count
        else:
            for c, endpoints in blocked_by.items():
                openings[c][target] = endpoints
    return openings, dependencies


def serialize(groups):
    return [dict(cell=c, views=[dict(target=t, endpoints=n) for t, n in targets.items()])
            for c, targets in sorted(groups.items())]


def analyze(m, request, arrived):
    free, hits = (set(map(tuple, m[k])) for k in ('free', 'blocked'))
    free -= hits
    start = tuple(m['position_m'])
    limit = remaining_route_budget(start, request['remaining_route_sections'], ROUTE_BUDGET_M)
    routes = distances(start, free, hits, limit, set(map(tuple, request['visited_goals'])))
    disputes = {tuple(c) for c, n in m['scan_history']['free'] if n >= 3 and tuple(c) in hits}
    frontiers = {c for c in unknown_frontiers(free, hits) if c[2] >= 0}
    model = viewpoint_model(m, request)

    def visible(point, targets, grid):
        return model.visible(point, targets, grid, VIEW_RANGE_M, LIDAR_OFFSET[2])

    openings, dependencies = audit_views(frontiers, routes, free, disputes, arrived & free, visible)
    return dict(disputes=len(disputes), openings=serialize(openings),
                dependencies=serialize(dependencies))


def inspect(folder):
    flight = folder/'flight'
    files = sorted(flight.glob('handoff_map-*.json'))
    if not files or any(p != handoff_files(flight, i)[1] for i, p in enumerate(files, 1)):
        raise ValueError(f'Missing snapshots in {flight}')
    maps = [json.loads(p.read_text()) for p in files]
    holds = json.loads((folder/'score/survey-holds.json').read_text())
    visits = defaultdict(list)
    for visit in observations(maps, holds):
        visits[visit['handoff']].append(visit)
    rows = []
    for i, m in enumerate(maps, 1):
        request = json.loads(handoff_files(flight, i)[0].read_text())
        if request['remaining_route_sections'] <= 0 or not request.get('propose_route', True):
            continue
        arrived = {v['cell'] for v in visits[i-1]}
        rows.append(dict(checkpoint=i, visits=visits[i], **analyze(m, request, arrived)))
    return dict(folder=folder.as_posix(), rows=rows)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folders', type=Path, nargs='+')
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    with args.output.open('x') as stream, ProcessPoolExecutor(max_workers=3) as pool:
        for report in pool.map(inspect, args.folders):
            print(json.dumps(report), file=stream, flush=True)
            print(report['folder'], len(report['rows']), flush=True)
