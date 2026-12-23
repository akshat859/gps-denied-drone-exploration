"""Filter exploration rewards in the simulator's registered floor frame."""
from gazebo.shared_verification import shared_survey


def floor_view(predict):
    def visible(position, targets, *args):
        return predict(position, {cell for cell in targets if cell[2] >= 0}, *args)
    return visible


def above_floor_survey(*args, **options):
    # Candidate views depend on one fixed map and one frontier set in this
    # call. Cache those predictions only for the duration of the decision.
    predict = options['view_model']
    cache = {}

    def cached(position, targets, free, reach, height):
        key = tuple(position)
        if key not in cache:
            cache[key] = predict(position, targets, free, reach, height)
        return cache[key] & targets

    original = shared_survey(*args, **dict(options, view_model=cached))
    survey = original[2]
    if survey.get('survey_kind') != 'unknown':
        return original
    targets = survey['survey_target_voxels']
    useful = [cell for cell in targets if cell[2] >= 0]
    if len(useful) == len(targets):
        return original
    if useful and survey['survey_goal_retained']:
        return original[0], original[1], dict(survey, survey_target_voxels=useful)

    # A capped search must not change the remaining mission budget. Keep the
    # original endpoint available when it still offers real exploration.
    options['view_model'] = floor_view(cached)
    if survey['survey_goal_retained']:
        options['previous'] = dict(options['previous'], survey_target_voxels=[], survey_resume=None)
    if not useful:
        return shared_survey(*args, **options)
    limit = options.get('max_goal_distance_m')
    options['max_goal_distance_m'] = survey['survey_full_route_distance_m']
    outcome, route, revised = shared_survey(*args, **options)
    if revised.get('survey_kind') != 'unknown' or len(revised['survey_target_voxels']) < len(useful):
        return original[0], original[1], dict(survey, survey_target_voxels=useful)
    return outcome, route, dict(revised, survey_goal_budget_m=limit)
