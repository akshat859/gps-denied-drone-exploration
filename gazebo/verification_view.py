"""Seek additional frontier views during a scheduled verification detour."""
import math

from drone_inspection.frontier_3d import plan, unknown_frontiers
from gazebo.above_floor import above_floor_survey


def resume_distance(position, goal, free, hits, radius, limit):
    _, path = plan(position, free, hits, limit, radius,
                   target_goal=goal, require_clear_descent=True)
    return sum(map(math.dist, path, path[1:])) if path else math.inf


def verification_view_survey(position, free, hits, budget_m, radius, **options):
    original = above_floor_survey(position, free, hits, budget_m, radius, **options)
    outcome, path, survey = original
    resume = survey.get('survey_resume')
    limit = options.get('max_goal_distance_m')
    refine = options.get('verification_refine')
    score = options.get('verification_score')
    if (not path or survey.get('survey_kind') != 'conflicts' or survey.get('survey_transit')
            or not resume or resume['survey_kind'] != 'unknown' or limit is None
            or limit <= budget_m or not refine or not score):
        return original

    old = path[-1]
    required = set(map(tuple, survey['survey_target_voxels']))
    distance = survey['survey_full_route_distance_m']
    if not required or score(old, required, distance)[0] <= 0:
        return original
    goal = tuple(resume['survey_goal_m'])
    back = resume_distance(old, goal, free, hits, radius, limit - budget_m)
    if not math.isfinite(back):
        return original
    reach, height = options['view_range_m'], options['sensor_height_m']
    grid = free - hits
    predict = options['view_model']
    quick = options['verification_view_model']
    targets = {c for c in unknown_frontiers(free, hits) if c[2] >= 0}
    existing = predict(old, targets, grid, reach, height)
    if not targets - existing:
        return original
    # Preserve all stable conflict views, including those outside the current hold.
    protected = refine(old, set(options['reobserve']), grid, reach, height)
    if not required <= protected:
        return original

    def additional(point, cells, traversable, view_range, sensor_height):
        if point == old or not protected <= quick(point, protected, traversable, view_range, sensor_height):
            return set()
        seen = predict(point, cells, traversable, view_range, sensor_height)
        if not existing < seen:
            return set()
        if not protected <= refine(point, protected, traversable, view_range, sensor_height):
            return set()
        return seen - existing

    def rank(point, extra, travel):
        # The hold estimator depends on both distance and the target set.
        if not extra or abs(travel - distance) > 1e-9:
            return 0, 0
        onward = resume_distance(point, goal, free, hits, radius, back)
        if onward > back + 1e-9:
            return 0, 0
        return len(extra), -(travel + onward)

    _, route = plan(position, free, hits, min(distance, budget_m), radius,
                    require_clear_descent=True, excluded_goals=options['excluded_goals'],
                    revisit_visible=True, observation_targets=targets, view_model=additional,
                    observation_score=rank, view_range_m=reach, sensor_height_m=height)
    if not route:
        return original
    point = route[-1]
    travel = sum(map(math.dist, route, route[1:]))
    onward = resume_distance(point, goal, free, hits, radius, back)
    extra = predict(point, targets, grid, reach, height) - existing
    return outcome, route, dict(survey, survey_goal_m=point, survey_full_route_distance_m=travel,
                               survey_replaced_goal_m=old, survey_original_distance_m=distance,
                               survey_original_onward_m=back, survey_revised_onward_m=onward,
                               survey_extra_frontiers=sorted(extra))
