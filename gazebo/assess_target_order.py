"""Replay a distant goal when a separate near stop strands all other views."""
import math

from drone_inspection.frontier_3d import remaining_route_budget, unknown_frontiers
from drone_inspection.gps_denied_hover import leg_setpoint
from drone_inspection.gps_free_map import LIDAR_OFFSET, MAP_SCAN_INTERVAL_NS, VIEW_RANGE_M
from drone_inspection.registered_handoff import ROUTE_BUDGET_M, leg_envelope_confirmed, route_segments
from drone_inspection.sitl_route import PLANNED_SPEED_M_S
from gazebo.inspect_verification_budget import distances
from gazebo.late_views import route


def passage(path, visible):
    """Longest uninterrupted predicted sight line during a single moving segment."""
    interval = MAP_SCAN_INTERVAL_NS // 1_000_000
    offsets = [(0., 0., 0.)] + [tuple(d if i == axis else 0. for i in range(3))
                               for axis in range(3) for d in (-.03, .03)]
    phases = range(0, interval, interval // 4)
    longest = {(shift, phase): 0 for shift in offsets for phase in phases}
    for a, b in zip(path, path[1:]):
        step = tuple(y-x for x, y in zip(a, b))
        duration = max(1000, math.ceil(1500 * math.hypot(*step) / PLANNED_SPEED_M_S))
        for key in longest:
            shift, phase = key
            count = 0
            origin = tuple(x+d for x, d in zip(a, shift))
            for t in range(phase, duration, interval):
                if not t:
                    continue
                count = count + 1 if visible(leg_setpoint(origin, step, t, duration)) else 0
                longest[key] = max(longest[key], count)
    nominal = [longest[offsets[0], phase] for phase in phases]
    return dict(nominal_counts=nominal, minimum_count=min(longest.values()),
                cases=len(longest), sample_interval_ms=interval)


def compare(start, selected, sections, free, hits, visited, predict):
    """Use only the current map. A passing observation never counts as confirmation."""
    grid = free - hits
    targets = {c for c in unknown_frontiers(free, hits) if c[2] >= 0} - selected
    limit = remaining_route_budget(start, sections, ROUTE_BUDGET_M)

    def visible(p, cells):
        return predict(p, cells, grid, VIEW_RANGE_M, LIDAR_OFFSET[2])

    options = []
    for goal, distance in distances(start, free, hits, limit, visited).items():
        gain = visible(goal, targets)
        if not gain:
            continue
        path = route(start, goal, free, hits, limit)
        if not path or not math.isclose(sum(map(math.dist, path, path[1:])), distance):
            raise ValueError('Could not reconstruct distant route')
        # Apply the actual section cap, including the measured connector.
        length = 0.
        last = 0
        for i, (a, b) in enumerate(zip(path, path[1:]), 1):
            if length + math.dist(a, b) > ROUTE_BUDGET_M + 1e-12:
                break
            length += math.dist(a, b)
            last = i
        if not last or last == len(path)-1:
            continue
        first = route_segments(path[:last+1])
        onward = route_segments(path[last:])
        remaining = remaining_route_budget(first[-1], sections-1, ROUTE_BUDGET_M)
        if distance - length > remaining + 1e-9:
            continue
        if not all(leg_envelope_confirmed(leg, grid) for leg in (first, onward)):
            continue
        sight = passage(first, lambda p: selected <= visible(p, selected))
        if not sight['minimum_count']:
            continue
        options.append(dict(first=first[-1], second=goal, selected=sorted(selected),
                            additional=sorted(gain), first_m=length, onward_m=distance-length,
                            onward_limit_m=remaining, legs=(first, onward), passage=sight))
    return min(options, key=lambda o: (-o['passage']['minimum_count'], -len(o['additional']),
                                      o['onward_m'], o['second']), default=None)
