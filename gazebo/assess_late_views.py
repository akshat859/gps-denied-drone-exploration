"""Replay late one-cell exploration ties and check a concrete second view."""
import argparse
from collections import Counter
import json
from pathlib import Path

from drone_inspection.frontier_3d import unknown_frontiers
from drone_inspection.gps_free_map import LIDAR_OFFSET, VIEW_RANGE_M
from drone_inspection.multilevel import read_room
from drone_inspection.registered_handoff import handoff_files
from drone_inspection.vertical_trial import clearance_bound
from gazebo.inspect_frontier_access import viewpoint_model
from gazebo.late_views import choose, eligible, route


def check_next(choice, snapshot, request):
    free, hits = (set(map(tuple, snapshot[k])) for k in ('free', 'blocked'))
    first, second = choice['first'], choice['second']
    pending = set(choice['additional']) & unknown_frontiers(free, hits)
    visible = viewpoint_model(snapshot, request).visible(
        second, pending, free - hits, VIEW_RANGE_M, LIDAR_OFFSET[2])
    limit = choice['onward_limit_m']
    return dict(still_visible=sorted(visible),
                reachable=bool(route(first, second, free, hits, limit)),
                original_reachable=bool(route(choice['original'], second, free, hits, limit)))


def evaluate(run, room, obstacles, replay_root=None, *, target_order=False):
    folder = run if replay_root is None else (
        replay_root / run.resolve().relative_to(Path('output/gazebo').resolve()))
    files = sorted(folder.glob('handoff_map-*.json'))
    if not files or files != [handoff_files(folder, i)[1] for i in range(1, len(files)+1)]:
        raise ValueError(f'Incomplete map series in {folder}')
    counts = Counter(checkpoints=len(files))
    changes = []
    for i, path in enumerate(files, 1):
        snapshot = json.loads(path.read_text())
        if snapshot.get('survey_kind') != 'unknown':
            continue
        request = json.loads(handoff_files(run, i)[0].read_text())
        sections = request['remaining_route_sections']
        if not request.get('propose_route', True) or not eligible(snapshot, sections):
            continue
        free, hits = (set(map(tuple, snapshot[k])) for k in ('free', 'blocked'))
        start = tuple(snapshot['position_m'])
        original = tuple(snapshot['survey_goal_m'])
        inputs = (set(map(tuple, snapshot['survey_target_voxels'])), sections,
                  free, hits, set(map(tuple, request['visited_goals'])),
                  viewpoint_model(snapshot, request).visible)
        choice = choose(start, original, *inputs)
        counts[choice['status']] += 1
        if target_order and choice['status'] == 'stranded':
            from gazebo.assess_target_order import compare
            choice = compare(start, *inputs)
            if choice is None:
                continue
            choice.update(status='distant_first', original=original,
                          original_m=snapshot['survey_full_route_distance_m'])
        elif choice['status'] != 'changed':
            continue
        # Reference geometry and later observations are scoring inputs only.
        choice.update(checkpoint=i, sections=sections,
                      clearance_m=[clearance_bound(p, room, obstacles) for p in choice['legs']])
        if i < len(files):
            choice['next_map'] = check_next(choice, json.loads(files[i].read_text()),
                                            json.loads(handoff_files(run, i+1)[0].read_text()))
        changes.append(choice)
    return dict(folder=str(folder), counts=counts, changes=changes)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', nargs='+', type=Path)
    parser.add_argument('--replay-root', type=Path)
    parser.add_argument('--target-order', action='store_true',
                        help='Also score distant routes when separate stops cannot fit')
    args = parser.parse_args()
    room, obstacles = read_room(Path('gazebo/worlds/partitioned_inspection.sdf'))
    for run in args.runs:
        print(json.dumps(evaluate(run, room, obstacles, args.replay_root,
                                  target_order=args.target_order)))
