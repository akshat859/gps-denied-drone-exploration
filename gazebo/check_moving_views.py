"""Check moving sight lines against subsequent maps on recorded late routes."""
import argparse
from collections import Counter
import json
from pathlib import Path

from drone_inspection.frontier_3d import unknown_frontiers
from drone_inspection.gps_free_map import LIDAR_OFFSET, VIEW_RANGE_M
from drone_inspection.multilevel import free_voxels, read_room
from drone_inspection.registered_handoff import handoff_files
from gazebo.assess_target_order import passage
from gazebo.inspect_frontier_access import viewpoint_model


def evaluate(run, reference):
    handoffs = json.loads((run/'hover_events.json').read_text())['registered_sortie']['handoffs']
    rows = []
    routes = 0
    for i, record in enumerate(handoffs[:-1], 1):
        if record['outcome'] != 'completed':
            continue
        q, m = handoff_files(run, i)
        request = json.loads(q.read_text())
        if not 1 <= request['remaining_route_sections'] <= 4:
            continue
        snapshot = json.loads(m.read_text())
        path = snapshot['path_m']
        if not path or path[1:] != [s['target_enu_m'] for s in record['segments']]:
            raise ValueError(f'Route mismatch at {run} checkpoint {i}')
        routes += 1
        free, hits = (set(map(tuple, snapshot[k])) for k in ('free', 'blocked'))
        grid = free - hits
        model = viewpoint_model(snapshot, request)

        def visible(p, cells):
            return model.visible(p, cells, grid, VIEW_RANGE_M, LIDAR_OFFSET[2])

        # Exclude any cell predicted visible at a stationary waypoint.
        targets = {c for c in unknown_frontiers(free, hits) if c[2] >= 0}
        for p in path:
            targets -= visible(p, targets)
        later = json.loads(handoff_files(run, i+1)[1].read_text())
        confirmed, blocked = (set(map(tuple, later[k])) for k in ('free', 'blocked'))
        for cell in sorted(targets):
            sight = passage(path, lambda p: visible(p, {cell}))
            if not sight['minimum_count']:
                continue
            outcome = 'blocked' if cell in blocked else 'free' if cell in confirmed else 'unknown'
            rows.append(dict(checkpoint=i, cell=cell, outcome=outcome,
                             reference_free=cell in reference, **sight))
    return dict(run=str(run), routes=routes, rows=rows, outcomes=Counter(r['outcome'] for r in rows))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', nargs='+', type=Path)
    parser.add_argument('--world', type=Path, default=Path('gazebo/worlds/partitioned_inspection.sdf'))
    args = parser.parse_args()
    reference = free_voxels(*read_room(args.world))
    for run in args.runs:
        print(json.dumps(evaluate(run, reference)), flush=True)
