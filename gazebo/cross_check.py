"""Verify a newly cleared, repeatedly disputed cell from a second sight line."""
import math

from drone_inspection.frontier_3d import center, plan, remaining_route_budget
from drone_inspection.gps_free_map import (
    CONFLICT_CLEAR_SCANS, CONFLICT_VIEW_SEPARATION_M, ENVELOPE_RADIUS_M, LIDAR_OFFSET, VIEW_RANGE_M,
)
from drone_inspection.registered_handoff import ROUTE_BUDGET_M, leg_envelope_confirmed, route_segments
from gazebo.retained_shortcut import shortcut_survey


def sight_angle(start, goal, cell):
    target = center(cell)

    def direction(point):
        return (point[0]-target[0], point[1]-target[1], point[2]+LIDAR_OFFSET[2]-target[2])

    a, b = direction(start), direction(goal)
    scale = math.hypot(*a) * math.hypot(*b)
    if not scale:
        return 0.
    cosine = sum(x*y for x, y in zip(a, b)) / scale
    return math.degrees(math.acos(max(-1., min(1., cosine))))


def recent_conflicts(previous, free, hits):
    if (previous.get('survey_kind') != 'conflicts' or previous.get('survey_transit')
            or previous.get('survey_required_free_scans', 0) < CONFLICT_CLEAR_SCANS):
        return set()
    repeated = {tuple(c) for c, count in previous['scan_history']['returns'] if count >= 2}
    return ((free - hits) & repeated & set(map(tuple, previous['blocked']))
            & set(map(tuple, previous['survey_target_voxels'])))


def cross_check_survey(position, free, hits, budget_m, radius, **options):
    original = shortcut_survey(position, free, hits, budget_m, radius, **options)
    outcome, path, survey = original
    limit = options.get('max_goal_distance_m')
    previous = options.get('previous') or {}
    refine = options.get('verification_refine')
    if (outcome != 'no_frontier_within_budget' or path or not refine or limit is None
            or budget_m != ROUTE_BUDGET_M or radius != ENVELOPE_RADIUS_M
            or options['view_range_m'] != VIEW_RANGE_M or options['sensor_height_m'] != LIDAR_OFFSET[2]
            or not math.isclose(limit, remaining_route_budget(position, 1, budget_m),
                                rel_tol=0, abs_tol=1e-9)):
        return original
    targets = recent_conflicts(previous, free, hits)
    if not targets or math.dist(position, previous['survey_goal_m']) > .15:
        return original

    def visible(point, cells, grid, reach, height):
        if math.dist(position, point) < CONFLICT_VIEW_SEPARATION_M:
            return set()
        distinct = {c for c in cells if sight_angle(position, point, c) >= 30}
        return refine(point, distinct, grid, reach, height) if distinct else set()

    # Do not rely on any cell under review for travel or emergency descent.
    usable = free - targets
    result, route = plan(position, usable, hits | targets, min(limit, budget_m), radius,
                         view_range_m=VIEW_RANGE_M, sensor_height_m=LIDAR_OFFSET[2],
                         excluded_goals=options['excluded_goals'], require_clear_descent=True,
                         revisit_visible=True, observation_targets=targets, view_model=visible,
                         observation_score=lambda _, seen, distance: (len(seen), -distance))
    if not route or not leg_envelope_confirmed(route_segments(route), usable - hits):
        return original
    seen = visible(route[-1], targets, usable - hits, VIEW_RANGE_M, LIDAR_OFFSET[2])
    if not seen:
        return original
    return result, route, dict(
        survey, survey_kind='cross_check', survey_target_voxels=sorted(seen),
        survey_goal_m=route[-1], survey_goal_retained=False, survey_transit=False,
        survey_goal_budget_m=limit, survey_full_route_distance_m=sum(map(math.dist, route, route[1:])),
        survey_min_angle_deg=min(sight_angle(position, route[-1], c) for c in seen))
