"""Simulator-only shortcut for retained two-section exploration goals."""
import math

from drone_inspection.frontier_3d import remaining_route_budget, unknown_frontiers
from drone_inspection.gps_free_map import ENVELOPE_RADIUS_M, LIDAR_OFFSET, VIEW_RANGE_M
from drone_inspection.registered_handoff import ROUTE_BUDGET_M, leg_envelope_confirmed, route_segments
from gazebo.assess_target_order import passage
from gazebo.inspect_verification_budget import distances
from gazebo.late_views import late_view_survey, route


def eligible(snapshot, sections):
    if (sections < 2 or snapshot.get('survey_kind') != 'unknown'
            or not snapshot.get('survey_goal_retained') or not snapshot.get('survey_transit')
            or snapshot.get('survey_resume') or not snapshot.get('path_m')):
        return False
    distance = snapshot['survey_full_route_distance_m']
    return ROUTE_BUDGET_M < distance <= remaining_route_budget(
        snapshot['position_m'], 2, ROUTE_BUDGET_M) + 1e-9


def alternative(start, free, hits, survey, waypoint, excluded, predict):
    goal = tuple(survey['survey_goal_m'])
    selected = set(map(tuple, survey['survey_target_voxels']))
    grid = free - hits
    targets = {c for c in unknown_frontiers(free, hits) if c[2] >= 0}
    if not selected or not selected <= targets:
        return None

    def visible(point, cells):
        return predict(point, cells, grid, VIEW_RANGE_M, LIDAR_OFFSET[2])

    previous = selected | visible(goal, targets) | visible(waypoint, targets)
    limit = remaining_route_budget(start, 1, ROUTE_BUDGET_M)
    choices = []
    for point, distance in distances(start, free, hits, limit, excluded).items():
        seen = visible(point, targets)
        if not selected <= seen or not seen - previous:
            continue
        path = route_segments(route(start, point, free, hits, limit))
        if not path or not leg_envelope_confirmed(path, grid):
            continue
        if not math.isclose(distance, sum(map(math.dist, path, path[1:]))):
            raise ValueError('Route reconstruction mismatch')
        passing = []
        for cell in sorted(previous - seen):
            result = passage(path, lambda p: visible(p, {cell}))
            if not result['minimum_count']:
                break
            passing.append(dict(cell=cell, **result))
        else:
            choices.append(dict(point=point, path=path, distance_m=distance,
                                original_m=survey['survey_full_route_distance_m'],
                                seen=sorted(seen), retained=sorted(selected), passing=passing,
                                added=sorted(seen - previous)))
    return min(choices, key=lambda c: (-len(c['added']), len(c['passing']),
                                       c['distance_m'], c['point']), default=None)


def shortcut_survey(position, free, hits, budget_m, radius, **options):
    original = late_view_survey(position, free, hits, budget_m, radius, distant_first=True, **options)
    outcome, path, survey = original
    limit = options.get('max_goal_distance_m')
    if (not path or limit is None or budget_m != ROUTE_BUDGET_M or radius != ENVELOPE_RADIUS_M
            or options['view_range_m'] != VIEW_RANGE_M or options['sensor_height_m'] != LIDAR_OFFSET[2]
            or limit + 1e-9 < remaining_route_budget(position, 2, budget_m)
            or not eligible(dict(survey, position_m=position, path_m=path), 2)):
        return original
    choice = alternative(position, free, hits, survey, path[-1],
                         set(map(tuple, options['excluded_goals'])), options['view_model'])
    if not choice:
        return original
    return outcome, choice['path'], dict(
        survey, survey_goal_m=choice['point'], survey_full_route_distance_m=choice['distance_m'],
        survey_goal_retained=False, survey_transit=False, survey_target_voxels=choice['seen'],
        survey_shortcut_original_goal_m=survey['survey_goal_m'],
        survey_shortcut_original_distance_m=choice['original_m'],
        survey_shortcut_added=choice['added'], survey_shortcut_passing=choice['passing'])
