"""Score precomputed sight-line warnings against separate recorded decisions."""
import argparse
import json
from collections import defaultdict
from pathlib import Path

from drone_inspection.multilevel import free_voxels, read_room
from drone_inspection.registered_handoff import handoff_files
from gazebo.score_frontier_access import score


def evaluate(row, current, following):
    if row['checkpoint'] != current['checkpoint'] or following['checkpoint'] != current['checkpoint'] + 1:
        raise ValueError('Expected consecutive matching checkpoints')
    eligible = {tuple(c['cell']) for c in current['cells'] if c['within_budget']}
    lost = eligible & {tuple(c['cell']) for c in following['cells'] if not c['reachable']}
    groups = {key: {tuple(d['cell']) for d in row['dependencies'] if d[key]}
              for key in ('required', 'weak', 'disputed')}
    groups.update(eligible=eligible, any=groups['weak'] | groups['disputed'],
                  shared=set(map(tuple, row['shared'])))
    if not groups['required'] <= eligible:
        raise ValueError('Inconsistent map and warning inputs')
    return {key: dict(count=len(cells), losses=len(cells & lost)) for key, cells in groups.items()}, lost


def report(flight, records, access, room, obstacles, reference):
    if [r['checkpoint'] for r in records] != [r['checkpoint'] for r in access]:
        raise ValueError('Mismatched flight decisions')
    final = json.loads(sorted(flight.glob('handoff_map-*.json'))[-1].read_text())
    final_free = set(map(tuple, final['free']))
    results = []
    for row, current, following in zip(records, access, access[1:]):
        counts, lost = evaluate(row, current, following)
        i = row['checkpoint']
        stops = {}
        if row['stops']:
            _, path = handoff_files(flight, i)
            m = json.loads(path.read_text())
            _, next_path = handoff_files(flight, i + 1)
            next_free = set(map(tuple, json.loads(next_path.read_text())['free']))
            for name, stop in row['stops'].items():
                candidate = dict(checkpoint=i, goal=m['survey_goal_m'],
                                 direct_m=m['survey_full_route_distance_m'],
                                 alternative=dict(goal=stop['goal'], visible=stop['cells'],
                                                  distance_m=stop['local_m'], onward_m=stop['onward_m']))
                audit = score(flight, candidate, room, obstacles, reference)
                if not audit['clearance_passed'] or audit['via_sections'] is None:
                    raise ValueError(f'Failed route check at {flight} {i}')
                if name == 'transit' and audit['via_sections'] != audit['direct_sections']:
                    raise ValueError('Transit swap changed the section count')
                cells = set(map(tuple, stop['cells']))
                stops[name] = dict(**audit, extra_m=stop['extra_m'], targets=len(cells),
                                   losses=sorted(cells & lost),
                                   missing_next=sorted((cells & reference) - next_free),
                                   missing_final=sorted((cells & reference) - final_free),
                                   reference_losses=sorted(cells & lost & reference))
        results.append(dict(flight=flight.as_posix(), checkpoint=i, counts=counts, stops=stops))
    return results


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('warnings', type=Path)
    parser.add_argument('access_directory', type=Path, help='Contains access-AUDIT-ram-SEED.jsonl files')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    room, obstacles = read_room(Path('gazebo/worlds/partitioned_inspection.sdf'))
    reference = free_voxels(room, obstacles)
    flights = defaultdict(list)
    for row in map(json.loads, args.warnings.read_text().splitlines()):
        flights[Path(row['flight'])].append(row)
    with args.output.open('x') as stream:
        for flight, records in flights.items():
            path = args.access_directory / f'access-{flight.parent.parent.name}-{flight.parent.name}.jsonl'
            access = list(map(json.loads, path.read_text().splitlines()))
            for result in report(flight, records, access, room, obstacles, reference):
                print(json.dumps(result), file=stream)
