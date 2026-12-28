"""Score earlier transit stops on saved decisions without using later maps for selection."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path

from drone_inspection.frontier_3d import swept_cells
from drone_inspection.gps_free_map import ENVELOPE_RADIUS_M
from drone_inspection.multilevel import read_room
from drone_inspection.registered_handoff import handoff_files, leg_envelope_confirmed
from drone_inspection.vertical_trial import clearance_bound
from gazebo.inspect_transit_clearance import candidates


def choose(original, alternatives):
    """Take the nearest earlier usable stop that preserves the trip forecast."""
    if not original['prior_conflicts']:
        return None
    for row in alternatives:
        via = row['avoiding_original_conflicts']
        if (via and not row['visited'] and not row['prior_conflicts']
                and via['sections'] <= original['sections']
                and via['travel_m'] <= original['travel_m'] + 1e-9
                and set(original['trip_targets']) <= set(via['trip_targets'])):
            return row


def exposure(point, grid):
    return sorted(swept_cells(point, point, ENVELOPE_RADIUS_M) - grid)


def evaluate(run, room, obstacles, replay_root=None):
    folder = run if replay_root is None else (
        replay_root / run.resolve().relative_to(Path('output/gazebo').resolve()))
    files = sorted(folder.glob('handoff_map-*.json'))
    if not files or files != [folder / f'handoff_map-{i:02}.json' for i in range(1, len(files)+1)]:
        raise ValueError(f'Incomplete map series in {folder}')
    counts = Counter(checkpoints=len(files))
    changes = []
    for i, path in enumerate(files, 1):
        snapshot = json.loads(path.read_text())
        if snapshot.get('survey_kind') != 'unknown' or not snapshot.get('survey_transit'):
            continue
        counts['transits'] += 1
        point = tuple(snapshot['path_m'][-1])
        envelope = swept_cells(point, point, ENVELOPE_RADIUS_M)
        if not any(n > 1 and tuple(c) in envelope for c, n in snapshot['scan_history']['returns']):
            continue
        counts['exposed'] += 1
        request = json.loads(handoff_files(run, i)[0].read_text())
        rows = candidates(snapshot, request)
        original = next(rows, None)
        if not original or not original['original'] or not math.isclose(
                original['travel_m'], snapshot['survey_full_route_distance_m']):
            counts['unreconstructed'] += 1
            continue
        stop = choose(original, rows)
        if stop is None:
            continue
        via = stop['avoiding_original_conflicts']
        route = list(map(tuple, snapshot['candidate_waypoints_m']))
        first = route[:route.index(stop['point'])+1]
        clearance = min(clearance_bound(p, room, obstacles) for p in (first, via['onward']))
        if clearance < .15:
            raise ValueError(f'Insufficient reference clearance at {path}')
        result = dict(checkpoint=i, original=point, earlier=stop['point'],
                      avoided=original['prior_conflicts'], clearance_m=clearance,
                      immediate_targets=[len(r['visible_targets']) for r in (original, stop)],
                      sections=[original['sections'], via['sections']],
                      distance_m=[original['travel_m'], via['travel_m']])
        # The next recorded map came from the original route. This only tests
        # geometry against that map, never predicted counterfactual sensing.
        if i < len(files):
            later = json.loads(files[i].read_text())
            grid = set(map(tuple, later['free'])) - set(map(tuple, later['blocked']))
            result.update(original_missing=exposure(point, grid),
                          earlier_missing=exposure(stop['point'], grid),
                          onward_clear=leg_envelope_confirmed(via['onward'], grid))
        changes.append(result)
    return dict(folder=str(folder), counts=counts, changes=changes)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', nargs='+', type=Path)
    parser.add_argument('--replay-root', type=Path)
    args = parser.parse_args()
    room, obstacles = read_room(Path('gazebo/worlds/partitioned_inspection.sdf'))
    for run in args.runs:
        print(json.dumps(evaluate(run, room, obstacles, args.replay_root)))
