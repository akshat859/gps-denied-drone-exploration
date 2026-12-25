"""Compare a nearby first waypoint with the direct route to a new exploration goal."""
import math

from drone_inspection.frontier_3d import CELL_SIZE_M, plan, remaining_route_budget, unknown_frontiers
from drone_inspection.gps_free_map import VERIFICATION_TRAVEL_S_PER_M
from gazebo.above_floor import above_floor_survey


def path_length(path):
    return sum(map(math.dist, path, path[1:]))


def forecast(first, onward, steps, visible):
    # The onward path starts at a grid center. Reserve a connector step
    # for each future section, including the final partial section.
    stops = list(onward[::steps])
    if stops[-1] != onward[-1]:
        stops.append(onward[-1])
    cells = set().union(*(visible(p) for p in stops))
    travel = path_length(first) + path_length(onward)
    duration = travel * VERIFICATION_TRAVEL_S_PER_M + 4.0 * len(stops)
    return cells, travel, len(stops), len(cells) / duration


def nearby_survey(position, free, hits, budget_m, radius, **options):
    original = above_floor_survey(position, free, hits, budget_m, radius, **options)
    outcome, path, survey = original
    limit = options.get('max_goal_distance_m')
    if (not path or survey.get('survey_kind') != 'unknown' or survey.get('survey_goal_retained')
            or not survey.get('survey_transit') or survey.get('survey_resume') or limit is None
            or survey['survey_full_route_distance_m'] <= remaining_route_budget(position, 2, budget_m)):
        return original
    steps = math.floor(budget_m / CELL_SIZE_M) - 1
    if steps < 1:
        return original
    targets = {c for c in unknown_frontiers(free, hits) if c[2] >= 0}
    model = options['view_model']
    reach, height = options['view_range_m'], options['sensor_height_m']
    grid = free - hits
    goal = tuple(survey['survey_goal_m'])
    cache = {}

    def predict(p, cells, traversable, view_range, sensor_height):
        if p not in cache:
            cache[p] = model(p, targets, traversable, view_range, sensor_height)
        return cells & cache[p]

    def visible(p):
        return predict(p, targets, grid, reach, height)

    first_limit = min(budget_m, remaining_route_budget(position, 1, budget_m))
    _, local = plan(position, free, hits, first_limit, radius,
                    view_range_m=reach, sensor_height_m=height, view_model=predict,
                    revisit_visible=True, require_clear_descent=True,
                    excluded_goals=options['excluded_goals'], observation_targets=targets)
    if not local or local[-1] == path[-1] or 2 * len(visible(local[-1])) < len(visible(goal)):
        return original

    def remaining(p):
        return plan(p, free, hits, limit - first_limit, radius,
                    target_goal=goal, require_clear_descent=True)[1]

    onward = remaining(local[-1])
    direct = remaining(path[-1])
    if not onward or not direct:
        return original
    old, old_m, old_sections, old_rate = forecast(path, direct, steps, visible)
    new, new_m, new_sections, new_rate = forecast(local, onward, steps, visible)
    if (not math.isclose(old_m, survey['survey_full_route_distance_m'])
            or new_sections > old_sections + 1 or new_m > limit + 1e-9
            or len(new) <= len(old) or new_rate <= old_rate):
        return original
    # Remain in transit. The next measured snapshot revalidates the goal
    # and its route. No forecast is used as occupancy evidence.
    return outcome, local, dict(survey, survey_full_route_distance_m=new_m,
                                survey_direct_waypoint_m=path[-1], survey_direct_distance_m=old_m,
                                survey_direct_sections=old_sections, survey_nearby_sections=new_sections,
                                survey_direct_gain=len(old), survey_nearby_gain=len(new),
                                survey_added_frontiers=sorted(new - old),
                                survey_lost_frontiers=sorted(old - new))
