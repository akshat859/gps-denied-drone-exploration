"""Opt-in SITL planner for combining observations during short local stops."""
import math

from drone_inspection import gps_free_map
from drone_inspection.frontier_3d import plan, plan_survey


def shared_survey(position, free, hits, budget_m, radius, **options):
    """Keep local checks from costing a full extra section of backtracking."""
    selected = _combine(position, free, hits, budget_m, radius, **options)
    _, path, survey = selected
    if not path or not survey.get('survey_exploration_detour') or survey.get('survey_goal_retained'):
        return selected

    # A nearby verification pose can lead away from the exploration goal.
    # Compare actual grid routes, including descent clearance on both legs.
    goal = tuple(survey['survey_resume']['survey_goal_m'])
    limit = options.get('max_goal_distance_m')
    onward_budget = math.inf if limit is None else max(0., limit - budget_m)
    _, onward = plan(path[-1], free, hits, onward_budget, radius,
                     target_goal=goal, require_clear_descent=True)
    if not onward:
        return selected
    direct = plan_survey(position, free, hits, budget_m, radius,
                         **dict(options, early_verification=False))
    outcome, route, proposal = direct
    if (not route or not proposal.get('survey_goal_retained')
            or proposal.get('survey_kind') != 'unknown' or proposal['survey_goal_m'] != goal):
        return selected
    via = survey['survey_full_route_distance_m'] + sum(
        math.dist(a, b) for a, b in zip(onward, onward[1:]))
    extra = via - proposal['survey_full_route_distance_m']
    if extra <= budget_m + 1e-9:
        return selected
    return outcome, route, dict(proposal, survey_skipped_detour_extra_m=extra,
                                survey_skipped_detour_goal_m=path[-1])


def _combine(position, free, hits, budget_m, radius, **options):
    original = plan_survey(position, free, hits, budget_m, radius, **options)
    outcome, path, survey = original
    if (not path or survey.get('survey_goal_retained') or survey.get('survey_transit')
            or not (survey.get('survey_resume') or survey.get('survey_followup'))):
        return original

    # The recorded scorer returns confirmations per second. At zero travel
    # distance a single confirmation in the minimum four-second hold scores
    # 1/4. Restrict both the original and extra targets to that same hold.
    score = options['verification_score']
    required = set(map(tuple, survey['survey_target_voxels']))
    eligible = {cell for cell in options['reobserve'] if score(path[-1], {cell}, 0)[0] == .25}
    if not required or not required <= eligible or eligible == required:
        return original

    def rank(point, cells, distance):
        if not required <= cells:
            return (0., 0.)
        return score(point, cells, distance)

    limit = options.get('max_goal_distance_m')
    available = math.inf if limit is None else limit
    view = options['verification_view_model']
    refine = options['verification_refine']
    reach, height = options['view_range_m'], options['sensor_height_m']
    _, route = plan(position, free, hits, min(budget_m, available), radius,
                    view_range_m=reach, sensor_height_m=height, view_model=view,
                    revisit_visible=True, require_clear_descent=True,
                    excluded_goals=options['excluded_goals'], observation_targets=eligible,
                    observation_score=rank, observation_refine=refine)
    if not route:
        return original
    goal = route[-1]
    visible = refine(goal, eligible, free - hits, reach, height)
    distance = sum(math.dist(a, b) for a, b in zip(route, route[1:]))
    baseline = score(path[-1], required, survey['survey_full_route_distance_m'])
    if not required < visible or rank(goal, visible, distance) <= baseline:
        return original
    if survey.get('survey_resume'):
        _, onward = plan(goal, free, hits, max(0., available - budget_m), radius,
                         target_goal=tuple(survey['survey_resume']['survey_goal_m']),
                         require_clear_descent=True)
        if not onward:
            return original
    return outcome, route, dict(survey, survey_goal_m=goal, survey_target_voxels=sorted(visible),
                                survey_full_route_distance_m=distance,
                                survey_original_targets=sorted(required))


def install():
    gps_free_map.plan_survey = shared_survey
