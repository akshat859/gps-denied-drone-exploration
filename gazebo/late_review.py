"""One optional short verification stop before leaving a late survey area."""
import math

from drone_inspection.frontier_3d import plan, remaining_route_budget
from gazebo.above_floor import above_floor_survey


def distance(path):
    return sum(math.dist(a, b) for a, b in zip(path, path[1:]))


def review_survey(position, free, hits, budget_m, radius, **options):
    original = above_floor_survey(position, free, hits, budget_m, radius, **options)
    outcome, path, survey = original
    previous = options.get('previous') or {}
    if previous.get('survey_review_used'):
        return outcome, path, dict(survey, survey_review_used=True)
    limit = options.get('max_goal_distance_m')
    if (not path or survey.get('survey_kind') != 'unknown'
            or not survey.get('survey_goal_retained') or not survey.get('survey_transit')
            or limit is None or limit > remaining_route_budget(position, 8, budget_m) + 1e-9
            or limit < survey['survey_full_route_distance_m'] + budget_m
            or not options.get('verification_refine') or not options.get('verification_score')):
        return original

    # Only investigate persistent disputes that the planned endpoint would
    # miss. The single-cell score at zero travel is the reciprocal hold time.
    score = options['verification_score']
    conflicts = set(options['reobserve']).intersection(map(tuple, previous.get('blocked', ())))
    targets = {c for c in conflicts if score(position, {c}, 0)[0] >= 1 / 6}
    refine = options['verification_refine']
    view = free - hits, options['view_range_m'], options['sensor_height_m']
    if not targets:
        return original
    targets -= refine(path[-1], targets, *view)
    if not targets:
        return original
    _, local = plan(position, free, hits, min(1.5, budget_m), radius,
                    require_clear_descent=True, excluded_goals=options['excluded_goals'],
                    view_range_m=view[1], sensor_height_m=view[2], revisit_visible=True,
                    observation_targets=targets, view_model=options['verification_view_model'],
                    observation_score=score, observation_refine=refine)
    if not local:
        return original
    goal = tuple(survey['survey_goal_m'])
    _, onward = plan(local[-1], free, hits, limit - budget_m, radius,
                     require_clear_descent=True, target_goal=goal)
    travel = distance(local)
    if not onward or travel + distance(onward) > survey['survey_full_route_distance_m'] + 2 + 1e-9:
        return original
    seen = refine(local[-1], targets, *view)
    if not seen or score(local[-1], seen, travel)[0] <= 0:
        return original
    resume = {k: survey[k] for k in ('survey_goal_m', 'survey_target_voxels', 'survey_kind')}
    serviced = set(map(tuple, survey.get('survey_exploration_detours', ())))
    return outcome, local, dict(survey_kind='conflicts', survey_target_voxels=sorted(seen),
        survey_goal_m=local[-1], survey_goal_retained=False, survey_transit=False,
        survey_full_route_distance_m=travel, survey_goal_budget_m=limit,
        survey_review_used=True, survey_resume=resume, survey_exploration_detour=True,
        survey_exploration_detours=sorted(serviced | {goal}))
