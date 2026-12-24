"""Compare verification reach before and after recorded short stops on a frozen map."""
import argparse
import json
import math
from pathlib import Path

from drone_inspection.frontier_3d import plan, remaining_route_budget
from drone_inspection.gps_free_map import ENVELOPE_RADIUS_M, LIDAR_OFFSET, ReplayState, VIEW_RANGE_M
from drone_inspection.registered_handoff import (
    CombinedVerificationView, FREE_INTERIOR_MARGIN_M, ROUTE_BUDGET_M, handoff_files,
    heading, leg_envelope_confirmed,
)


def restore(snapshot):
    state = ReplayState()
    for name, counts in snapshot['scan_history'].items():
        getattr(state.history, name).update({tuple(c): n for c, n in counts})
    for prefix in ('', 'firm_'):
        recovery = snapshot['reconfirmation']
        for key, field in [('clear_scans', 'clear_scans'), ('origins', 'free_origins')]:
            getattr(state, prefix + field).update({tuple(c): v for c, v in recovery[prefix + key]})
        getattr(state, prefix + 'diverse_free').update(map(tuple, recovery[prefix + 'diverse']))
    for kind in ('wall', 'grazing'):
        # Only the aggregate pending hit count enters verification.
        counts = getattr(state, kind + '_returns')
        for i, (cell, _, n) in enumerate(snapshot['pending_' + kind + '_returns']):
            counts[tuple(cell), i] += n
    return state


def distances(start, free, blocked, limit, excluded):
    # Collect shortest grid distances using the planner's own swept and descent checks.
    result = {}

    def collect(goal, targets, distance):
        result[goal] = distance
        return 0, 0

    plan(start, free, blocked, limit, ENVELOPE_RADIUS_M, require_clear_descent=True,
         excluded_goals=excluded, view_range_m=VIEW_RANGE_M, revisit_visible=True,
         observation_targets=(), view_model=lambda *args: set(), observation_score=collect)
    return result


def summarize(options):
    """Count lost endpoints separately from cells with no other listed view."""
    lost = [row for row in options if not row['fits']]
    retained = {tuple(c) for row in options if row['fits'] for c in row['visible']}
    unavailable = {tuple(c) for row in lost for c in row['visible']} - retained
    return dict(viewpoints=len(options), outside_budget=len(lost),
                cells_without_remaining_view=sorted(unavailable),
                best_lost=max(lost, key=lambda row: row['score'], default=None))


def compare(m, request):
    state = restore(m)
    free, blocked = (set(map(tuple, m[k])) for k in ('free', 'blocked'))
    path = m['path_m']
    if not path or not leg_envelope_confirmed(path, free - blocked):
        raise ValueError('Unconfirmed local route')
    local = tuple(path[-1])
    sections = request['remaining_route_sections']
    budget = remaining_route_budget(local, sections - 1, ROUTE_BUDGET_M)
    limit = m['survey_goal_budget_m']
    excluded = set(map(tuple, request['visited_goals']))
    direct = distances(tuple(m['position_m']), free, blocked, limit, excluded)
    onward = distances(local, free, blocked, limit + ROUTE_BUDGET_M, excluded)
    if tuple(m['survey_goal_m']) != local or not math.isclose(
            direct[local], m['survey_full_route_distance_m']):
        raise ValueError('Local distance mismatch')
    yaw = heading(request['poses'][-1][2]) + m['mapping_heading'][1]
    view = CombinedVerificationView(yaw, FREE_INTERIOR_MARGIN_M,
                                    available_channels=set(map(tuple, m['view_available_channels'])))
    targets = {c for c in blocked if state.history.free[c] >= 3}
    served = set(map(tuple, m['survey_target_voxels'])) if m['survey_kind'] == 'conflicts' else set()
    rows = []
    for point, distance in direct.items():
        visible = view.verification_visible(point, state.verification_targets(point, targets),
                                            free - blocked, VIEW_RANGE_M, LIDAR_OFFSET[2])
        if point == local and served:
            check = state.verification_plan(served, distance)
            if not served <= visible or not math.isclose(check['score'][0], m['survey_confirmation_rate']):
                raise ValueError('Recorded verification mismatch')
        if point == local or not visible - served:
            continue
        estimate = state.verification_plan(visible - served, distance)
        rows.append(dict(goal=point, direct_m=distance, onward_m=onward.get(point),
                         via_m=direct[local]+onward[point] if point in onward else None,
                         fits=onward.get(point, math.inf) <= budget + 1e-9,
                         visible=sorted(visible - served), **estimate))
    return dict(local=local, local_m=direct[local], local_hold=m.get('survey_hold_s', 4),
                local_rate=m.get('survey_confirmation_rate'), budget_m=limit, remaining_m=budget,
                options=rows, **summarize(rows))


def inspect(folder):
    for file in sorted((folder/'flight').glob('handoff_map-*.json')):
        i = int(file.stem[-2:])
        if i < 17:
            continue
        m = json.loads(file.read_text())
        if not m.get('survey_goal_m') or m['survey_transit'] or m['survey_full_route_distance_m'] > 1.51:
            continue
        request, _ = handoff_files(file.parent, i)
        yield dict(folder=str(folder), checkpoint=i, **compare(m, json.loads(request.read_text())))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folders', type=Path, nargs='+')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    with args.output.open('x') as out:
        for folder in args.folders:
            for row in inspect(folder):
                print(json.dumps(row), file=out, flush=True)
                print(folder, row['checkpoint'], len(row['options']), flush=True)
