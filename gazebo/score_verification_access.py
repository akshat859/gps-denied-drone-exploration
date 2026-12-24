"""Score observed verification outcomes and bounded alternatives on frozen maps."""
import argparse
from collections import Counter
import json
from pathlib import Path

from drone_inspection.frontier_3d import plan, remaining_route_budget
from drone_inspection.gps_free_map import ENVELOPE_RADIUS_M, LIDAR_OFFSET, VIEW_RANGE_M
from drone_inspection.multilevel import free_voxels, read_room
from drone_inspection.registered_handoff import (
    CombinedVerificationView, FREE_INTERIOR_MARGIN_M, ROUTE_BUDGET_M, handoff_files,
    leg_envelope_confirmed,
)
from drone_inspection.vertical_trial import clearance_bound
from gazebo.inspect_frontier_access import viewpoint_model
from gazebo.inspect_verification_access import RayAudit
from gazebo.inspect_verification_budget import distances, restore
from gazebo.score_frontier_access import score, sections as section_count


def conditional_targets(model, point, audit, blocker, views):
    result = []
    for row in views:
        target = tuple(row['target'])
        audit.single.clear()
        seen = model.visible(point, {target}, audit, VIEW_RANGE_M, LIDAR_OFFSET[2])
        if not seen and blocker in audit.single:
            result.append(target)
    return result


def check_pair(m, pair, room, obstacles, reference, final_free):
    free, hits = (set(map(tuple, m[k])) for k in ('free', 'blocked'))
    points = [tuple(m['position_m']), pair['first'], pair['second'], tuple(m['survey_goal_m'])]
    clearances = []
    for a, b, length in zip(points, points[1:], pair['legs_m']):
        _, path = plan(a, free, hits, length + 1e-9, ENVELOPE_RADIUS_M,
                       target_goal=b, require_clear_descent=True)
        if not path or not leg_envelope_confirmed(path, free - hits):
            raise ValueError('Unconfirmed detour')
        clearances.append(clearance_bound(path, room, obstacles))
    if min(clearances) < .15:
        raise ValueError('Insufficient detour clearance')
    targets = set(pair['visible']) & reference
    return dict(clearance_m=min(clearances), reference_targets=sorted(targets),
                missing_final=sorted(targets - final_free))


def alternatives(m, request, openings):
    """Search one-section checks while retaining the original exploration goal."""
    if m.get('survey_kind') != 'unknown' or not m['survey_transit']:
        return []
    multiple = [o for o in openings if len(o['views']) >= 2]
    sections = request['remaining_route_sections']
    if not multiple or sections < 2:
        return []
    free, hits = (set(map(tuple, m[k])) for k in ('free', 'blocked'))
    free -= hits
    goal = tuple(m['survey_goal_m'])
    start = tuple(m['position_m'])
    limit = min(ROUTE_BUDGET_M, remaining_route_budget(start, 1, ROUTE_BUDGET_M))
    local = distances(start, free, hits, limit, set(map(tuple, request['visited_goals'])))
    onward = distances(goal, free, hits, remaining_route_budget(goal, sections - 1, ROUTE_BUDGET_M), set())
    state = restore(m)
    model = viewpoint_model(m, request)
    verify = CombinedVerificationView(model.heading, FREE_INTERIOR_MARGIN_M,
                                      available_channels=m['view_available_channels'])
    audit = RayAudit(free)
    results = []
    for opening in multiple:
        c = tuple(opening['cell'])
        choices, pairs = [], []
        for p, distance in local.items():
            if p not in onward:
                continue
            estimate = state.verification_plan({c}, distance)
            if not estimate['expected_confirmations']:
                continue
            eligible = state.verification_targets(p, {c})
            if not verify.verification_visible(p, eligible, free, VIEW_RANGE_M, LIDAR_OFFSET[2]):
                continue
            same_view = conditional_targets(model, p, audit, c, opening['views'])
            choices.append(dict(goal=p, distance_m=distance, onward_m=onward[p],
                                extra_m=distance+onward[p]-m['survey_full_route_distance_m'],
                                hold_s=estimate['hold_s'], visible=same_view))
            if sections < 3:
                continue
            nearby = distances(p, free, hits, remaining_route_budget(p, 1, ROUTE_BUDGET_M),
                               set(map(tuple, request['visited_goals'])))
            for q, step in nearby.items():
                if q not in onward:
                    continue
                rest = section_count(q, onward[q], sections - 2)
                if rest is None:
                    continue
                seen = conditional_targets(model, q, audit, c, opening['views'])
                if seen:
                    legs = [distance, step, onward[q]]
                    pairs.append(dict(first=p, second=q, legs_m=legs, via_sections=2+rest,
                                      extra_m=sum(legs)-m['survey_full_route_distance_m'],
                                      verification_hold_s=estimate['hold_s'], visible=seen))
        best = min(choices, key=lambda v: (-len(v['visible']), v['extra_m'], v['distance_m']),
                   default=None)
        pair = min(pairs, key=lambda v: (-len(v['visible']), v['via_sections'], v['extra_m']),
                   default=None)
        results.append(dict(cell=c, viewpoints=len(choices), choice=best, pair=pair))
    return results


def summarize(record, room, obstacles, reference):
    folder = Path(record['folder'])
    flight = folder/'flight'
    rows = record['rows']
    totals = Counter(decisions=len(rows))
    outcomes, proposals = [], []
    final = json.loads(sorted(flight.glob('handoff_map-*.json'))[-1].read_text())
    final_free = set(map(tuple, final['free']))
    for index, row in enumerate(rows):
        i = row['checkpoint']
        if i != index + 1:
            raise ValueError('Nonconsecutive decisions')
        openings = {tuple(o['cell']): o['views'] for o in row['openings']}
        totals['dispute_observations'] += row['disputes']
        totals['single_or_more'] += len(openings)
        totals['multiple'] += sum(len(v) >= 2 for v in openings.values())
        if row['visits']:
            totals['stops'] += 1
        for visit in row['visits']:
            totals[visit['status']] += 1
            totals['visits'] += 1
            immediate = visit['status'] in ('retained', 'lost')
            if immediate and index+1 < len(rows):
                totals['scorable_cleared'] += 1
            if visit['status'] == 'retained' and visit['first_reblocked'] is None:
                totals['never_reblocked_after_clear'] += 1
            if tuple(visit['cell']) in openings:
                totals['predicted_at_visit'] += 1
        for dep in row['dependencies']:
            if not index:
                raise ValueError('Dependency without preceding verification')
            previous = rows[index-1]
            visit = next(v for v in previous['visits'] if v['cell'] == dep['cell'])
            prior = next((o['views'] for o in previous['openings'] if o['cell'] == dep['cell']), [])
            for view in dep['views']:
                target = tuple(view['target'])
                outcomes.append(dict(**visit, **view, predicted=any(v['target'] == view['target'] for v in prior),
                                     reference=target in reference, final_free=target in final_free))
        if not any(len(v) >= 2 for v in openings.values()):
            continue
        q, path = handoff_files(flight, i)
        m = json.loads(path.read_text())
        for proposal in alternatives(m, json.loads(q.read_text()), row['openings']):
            choice = proposal['choice']
            if proposal['pair']:
                proposal['pair_audit'] = check_pair(m, proposal['pair'], room, obstacles,
                                                    reference, final_free)
            if choice:
                candidate = dict(checkpoint=i, direct_m=m['survey_full_route_distance_m'],
                                 goal=m['survey_goal_m'], alternative=choice)
                checks = score(flight, candidate, room, obstacles, reference)
                if not checks['clearance_passed'] or checks['via_sections'] is None:
                    raise ValueError(f'Invalid route at {flight} {i}')
                proposal.update(audit=checks, missing_final=sorted((set(choice['visible']) & reference) - final_free))
            proposals.append(dict(checkpoint=i, **proposal))
    return dict(folder=record['folder'], counts=totals, outcomes=outcomes, proposals=proposals)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('records', type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    room, obstacles = read_room(Path('gazebo/worlds/partitioned_inspection.sdf'))
    reference = free_voxels(room, obstacles)
    with args.output.open('x') as stream:
        for record in map(json.loads, args.records.read_text().splitlines()):
            print(json.dumps(summarize(record, room, obstacles, reference)), file=stream, flush=True)
