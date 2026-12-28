"""Replay late one-cell exploration ties and check a concrete second view."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path

from drone_inspection.frontier_3d import plan, remaining_route_budget, unknown_frontiers
from drone_inspection.gps_free_map import ENVELOPE_RADIUS_M, LIDAR_OFFSET, VIEW_RANGE_M
from drone_inspection.multilevel import read_room
from drone_inspection.registered_handoff import ROUTE_BUDGET_M, handoff_files
from drone_inspection.vertical_trial import clearance_bound
from gazebo.inspect_frontier_access import viewpoint_model
from gazebo.inspect_verification_budget import distances


def eligible(snapshot, sections):
    return (2 <= sections <= 4 and snapshot.get('survey_kind') == 'unknown'
            and not snapshot['survey_goal_retained'] and not snapshot['survey_transit']
            and not snapshot.get('survey_resume')
            and len(snapshot['survey_target_voxels']) == 1)


def route(start, goal, free, hits, limit):
    return plan(start, free, hits, limit, ENVELOPE_RADIUS_M,
                require_clear_descent=True, target_goal=goal)[1]


def choose(start, original, selected, sections, free, hits, visited, predict):
    """Break a tie only if the recorded stop strands every other target."""
    budget = remaining_route_budget(start, sections, ROUTE_BUDGET_M)
    direct = distances(start, free, hits, budget, visited)
    first_limit = remaining_route_budget(start, 1, ROUTE_BUDGET_M)
    targets = {c for c in unknown_frontiers(free, hits) if c[2] >= 0}
    grid = free - hits
    views = {p: predict(p, targets, grid, VIEW_RANGE_M, LIDAR_OFFSET[2])
             for p in direct}
    if original not in direct or direct[original] > first_limit + 1e-9 or views[original] != selected:
        return dict(status='unmatched')
    seconds = {p for p, cells in views.items() if cells - selected}
    if not seconds:
        return dict(status='no_second_view')
    onward_limit = remaining_route_budget(original, sections - 1, ROUTE_BUDGET_M)

    firsts = {p for p, cells in views.items()
              if cells == selected and direct[p] <= first_limit + 1e-9}
    # Grid-centre edges have symmetric swept and descent checks. Search
    # from the smaller set, then reconstruct the winning legs forward.
    reverse = len(seconds) < len(firsts)
    sources, ends = (seconds, firsts) if reverse else (firsts, seconds)
    pairs = []
    for source in sources:
        onward = distances(source, free, hits, onward_limit, visited)
        for end in ends.intersection(onward):
            first, second = (end, source) if reverse else (source, end)
            if first == original:
                return dict(status='already_reachable')
            pairs.append((-len(views[second] - selected), onward[end], direct[first], first, second))
    if not pairs:
        return dict(status='stranded')
    _, distance, initial, first, second = min(pairs)
    legs = (route(start, first, free, hits, first_limit),
            route(first, second, free, hits, onward_limit))
    for leg, expected in zip(legs, (initial, distance)):
        if not leg or not math.isclose(sum(map(math.dist, leg, leg[1:])), expected):
            raise ValueError('Could not reconstruct both legs')
    return dict(status='changed', original=original, original_m=direct[original],
                alternatives=len({pair[3] for pair in pairs}), first=first, second=second,
                selected=sorted(selected), additional=sorted(views[second] - selected),
                first_m=initial, onward_m=distance, onward_limit_m=onward_limit, legs=legs)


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


def evaluate(run, room, obstacles, replay_root=None):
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
        choice = choose(tuple(snapshot['position_m']), tuple(snapshot['survey_goal_m']),
                        set(map(tuple, snapshot['survey_target_voxels'])), sections,
                        free, hits, set(map(tuple, request['visited_goals'])),
                        viewpoint_model(snapshot, request).visible)
        counts[choice['status']] += 1
        if choice['status'] != 'changed':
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
    args = parser.parse_args()
    room, obstacles = read_room(Path('gazebo/worlds/partitioned_inspection.sdf'))
    for run in args.runs:
        print(json.dumps(evaluate(run, room, obstacles, args.replay_root)))
