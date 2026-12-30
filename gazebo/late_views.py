"""Opt-in simulator tie break for exploration near the section limit."""
import math

from drone_inspection.frontier_3d import plan, remaining_route_budget, unknown_frontiers
from drone_inspection.gps_free_map import ENVELOPE_RADIUS_M, LIDAR_OFFSET, VIEW_RANGE_M
from drone_inspection.registered_handoff import ROUTE_BUDGET_M
from gazebo.above_floor import above_floor_survey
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


def late_view_survey(position, free, hits, budget_m, radius, *, distant_first=False, **options):
    original = above_floor_survey(position, free, hits, budget_m, radius, **options)
    outcome, path, survey = original
    limit = options.get('max_goal_distance_m')
    if (not path or limit is None or budget_m != ROUTE_BUDGET_M or radius != ENVELOPE_RADIUS_M
            or options['view_range_m'] != VIEW_RANGE_M or options['sensor_height_m'] != LIDAR_OFFSET[2]):
        return original
    sections = next((n for n in range(2, 5) if math.isclose(
        remaining_route_budget(position, n, budget_m), limit, rel_tol=0, abs_tol=1e-9)), 0)
    if not eligible(survey, sections) or tuple(survey['survey_goal_m']) != path[-1]:
        return original
    inputs = (set(map(tuple, survey['survey_target_voxels'])), sections, free, hits,
              set(map(tuple, options['excluded_goals'])), options['view_model'])
    choice = choose(position, path[-1], *inputs)
    if distant_first and choice['status'] == 'stranded':
        from gazebo.assess_target_order import compare
        via = compare(position, *inputs)
        if via is not None:
            # Retain only the distant goal for revalidation at the next handoff.
            # The passing view is a forecast, never a map update.
            return outcome, via['legs'][0], dict(
                survey, survey_goal_m=via['second'], survey_transit=True,
                survey_target_voxels=via['additional'],
                survey_full_route_distance_m=via['first_m'] + via['onward_m'],
                survey_original_goal_m=path[-1], survey_passing_targets=via['selected'],
                survey_passage_forecast=via['passage'])
    if choice['status'] != 'changed':
        return original
    # Commit only the first view. Replan from fresh measurements at arrival.
    return outcome, choice['legs'][0], dict(
        survey, survey_goal_m=choice['first'], survey_full_route_distance_m=choice['first_m'],
        survey_original_goal_m=choice['original'], survey_next_view_m=choice['second'],
        survey_next_distance_m=choice['onward_m'], survey_next_targets=choice['additional'])
