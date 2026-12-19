"""Replay recorded scans and propose clearance-checked indoor routes offline."""

import argparse
import csv
import math
from bisect import bisect_left
from collections import Counter, deque
from itertools import product
from pathlib import Path

from .clearance import AIRFRAME_RADIUS_M, read_trajectory
from .frontier import box_distance
from .multilevel import Point3, Voxel
from .replay import MAX_SKEW_NS
from .stage1 import CELL_SIZE_M, grid_cells_along
from .voxel_coverage import combined_evidence

AXIS_STEPS = ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1))


def neighbors(cell: Voxel):
    x, y, z = cell
    for dx, dy, dz in AXIS_STEPS:
        yield x + dx, y + dy, z + dz


def center(cell: Voxel) -> Point3:
    x, y, z = cell
    return tuple((index + 0.5) * CELL_SIZE_M for index in (x, y, z))


def remaining_route_budget(position: Point3, sections: int, section_budget_m: float) -> float:
    """Reserve a grid step per section while including the current connector."""
    if sections <= 0:
        return 0.0
    grid_center = center(tuple(math.floor(value / CELL_SIZE_M) for value in position))
    return sections * max(0.0, section_budget_m - CELL_SIZE_M) + math.dist(position, grid_center)


def swept_cells(start: Point3, end: Point3, radius: float) -> set[Voxel]:
    """Cover a swept sphere on axis-aligned legs, and overbound diagonal connectors."""
    ranges = [range(math.ceil((min(a, b) - radius) / CELL_SIZE_M) - 1,
                    math.floor((max(a, b) + radius) / CELL_SIZE_M) + 1)
              for a, b in zip(start, end, strict=True)]
    return {cell for cell in product(*ranges)
            if box_distance(start, end, tuple(i * CELL_SIZE_M for i in cell),
                            tuple((i + 1) * CELL_SIZE_M for i in cell)) <= radius + 1e-12}


def landing_cells(start: Point3, end: Point3, radius: float) -> set[Voxel]:
    """Cover a descent from any point along the leg to the nominal floor at z=0."""
    layer_center = CELL_SIZE_M / 2
    footprint = swept_cells((*start[:2], layer_center), (*end[:2], layer_center), radius)
    top = math.floor(max(start[2], end[2]) / CELL_SIZE_M)
    return {(i, j, k) for i, j, layer in footprint if layer == 0 for k in range(top + 1)}


def unknown_frontiers(free, hits):
    known = free | hits
    return {neighbor for cell in free - hits for neighbor in neighbors(cell) if neighbor not in known}


def plan(position: Point3, free: set[Voxel], hits: set[Voxel], budget_m: float,
         radius: float = AIRFRAME_RADIUS_M, *, view_range_m: float | None = None,
         sensor_height_m: float = 0.0, vertical_only: bool = False,
         require_clear_descent: bool = False, excluded_goals=(), reobserve=(),
         surface_targets=(), view_model=None, revisit_visible=False,
         target_goal=None, observation_targets=None, observation_score=None,
         observation_refine=None) -> tuple[str, tuple[Point3, ...]]:
    traversable = free - hits
    known = free | hits
    if not swept_cells(position, position, radius) <= traversable:
        return "insufficient_start_clearance", ()

    start = tuple(math.floor(value / CELL_SIZE_M) for value in position)
    start_center = center(start)
    connector = math.dist(position, start_center)
    if not swept_cells(position, start_center, radius) <= traversable:
        return "blocked_grid_connector", ()
    if require_clear_descent and not landing_cells(position, start_center, radius) <= traversable:
        return "unconfirmed_connector_descent", ()

    if view_range_m is not None:
        predict_view = visible_frontiers if view_model is None else view_model
        frontiers = (unknown_frontiers(free, hits) if observation_targets is None else set(observation_targets))
        frontiers.update(reobserve)
        unseen_from_start = (frontiers if revisit_visible else
                             frontiers - predict_view(position, frontiers, traversable, view_range_m,
                                                      sensor_height_m))
        new_surface_targets = set(surface_targets) - visible_top_faces(
            position, surface_targets, traversable, view_range_m, sensor_height_m)

    queue = deque([(start, 0)])
    parents = {start: None}
    best = None
    best_views = (0, 0, 0)
    while queue:
        cell, steps = queue.popleft()
        point = center(cell)
        if connector + (steps + 1) * CELL_SIZE_M > budget_m + 1e-12:
            continue
        for neighbor in neighbors(cell):
            if vertical_only and neighbor[:2] != cell[:2]:
                continue
            if neighbor in parents or neighbor not in traversable:
                continue
            goal = center(neighbor)
            if not swept_cells(point, goal, radius) <= traversable:
                continue
            if require_clear_descent and not landing_cells(point, goal, radius) <= traversable:
                continue
            parents[neighbor] = cell
            queue.append((neighbor, steps + 1))
            if goal in excluded_goals:
                continue
            if target_goal is not None:
                if goal == target_goal:
                    return "route_proposed", reconstruct_path(neighbor, parents, position)
                continue
            if view_range_m is None:
                if swept_cells(goal, goal, radius + CELL_SIZE_M) - known:
                    return "route_proposed", reconstruct_path(neighbor, parents, position)
            else:
                new_view = predict_view(goal, unseen_from_start, traversable, view_range_m, sensor_height_m)
                surface_view = visible_top_faces(goal, new_surface_targets, traversable,
                                                 view_range_m, sensor_height_m)
                value = ((len(new_view), 0) if observation_score is None else
                         observation_score(goal, new_view, connector + (steps + 1) * CELL_SIZE_M))
                score = (len(surface_view), *value)
                if score > best_views and observation_refine is not None:
                    # A target-removing refinement with a monotone score can
                    # only reduce this upper bound. Refine potential winners.
                    refined = observation_refine(goal, new_view, traversable, view_range_m, sensor_height_m)
                    assert refined <= new_view
                    value = ((len(refined), 0) if observation_score is None else
                             observation_score(goal, refined, connector + (steps + 1) * CELL_SIZE_M))
                    refined_score = (len(surface_view), *value)
                    assert refined_score <= score, "refinement requires a monotone observation score"
                    score = refined_score
                if score > best_views:
                    best, best_views = neighbor, score
    if best is not None:
        return "route_proposed", reconstruct_path(best, parents, position)
    return "no_frontier_within_budget", ()


def reconstruct_path(goal: Voxel, parents: dict[Voxel, Voxel | None], position: Point3) -> tuple[Point3, ...]:
    path = [center(goal)]
    previous = parents[goal]
    while previous is not None:
        path.append(center(previous))
        previous = parents[previous]
    if path[-1] != position:
        path.append(position)
    return tuple(reversed(path))


def newly_visible_frontiers(path: tuple[Point3, ...], free: set[Voxel], hits: set[Voxel],
                            range_m: float, sensor_height_m: float) -> set[Voxel]:
    frontiers = unknown_frontiers(free, hits)
    return (visible_frontiers(path[-1], frontiers, free - hits, range_m, sensor_height_m)
            - visible_frontiers(path[0], frontiers, free - hits, range_m, sensor_height_m))


def plan_survey(position, free, hits, budget_m, radius, *, view_range_m, sensor_height_m,
                view_model, excluded_goals=(), reobserve=(), previous=None, prefer_conflicts=False,
                max_goal_distance_m=None, verification_view_model=None, verification_score=None,
                verification_refine=None, early_verification=False):
    """Choose a reachable survey goal and return a bounded section of its route."""
    options = dict(view_range_m=view_range_m, sensor_height_m=sensor_height_m,
                   view_model=view_model, revisit_visible=True, require_clear_descent=True)
    previous = previous or {}
    serviced = set(map(tuple, previous.get("survey_exploration_detours", ())))
    goal_budget = math.inf if max_goal_distance_m is None else max_goal_distance_m
    resume = previous.get("survey_resume")
    if resume:
        detour_remaining = set(map(tuple, previous.get("survey_target_voxels", ()))).intersection(reobserve)
        reached = math.dist(position, previous["survey_goal_m"]) <= 0.15
        feasible = False
        if detour_remaining and not reached:
            _, detour_path = plan(position, free, hits, min(budget_m, goal_budget), radius,
                                  target_goal=tuple(previous["survey_goal_m"]), require_clear_descent=True)
            _, onward = plan(tuple(previous["survey_goal_m"]), free, hits,
                             max(0.0, goal_budget - budget_m), radius,
                             target_goal=tuple(resume["survey_goal_m"]), require_clear_descent=True)
            feasible = bool(detour_path and onward)
        if not detour_remaining or reached or not feasible:
            previous = dict(previous, **resume)
            resume = None
    goal = tuple(previous.get("survey_goal_m", ()))
    kind = previous.get("survey_kind")
    followup = bool(previous.get("survey_followup"))
    targets = set(map(tuple, previous.get("survey_target_voxels", ())))
    unfinished_verification = targets.intersection(reobserve) if kind == "conflicts" else set()
    remaining = targets - free - hits if kind == "unknown" else targets.intersection(reobserve)
    verification_view = verification_view_model or view_model
    verified_view = verification_refine or verification_view
    if goal and kind == "conflicts" and remaining:
        remaining = verified_view(goal, remaining, free - hits, view_range_m, sensor_height_m)
    path = ()
    retained = False
    if goal and remaining and math.dist(position, goal) > 0.15:
        retained_budget = min(budget_m, goal_budget) if followup else goal_budget
        _, path = plan(position, free, hits, retained_budget, radius, target_goal=goal, require_clear_descent=True)
        retained = bool(path)
        if retained:
            targets = remaining
            if followup and verification_score is not None:
                distance = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
                if verification_score(goal, remaining, distance)[0] <= 0:
                    path, retained = (), False
    if resume and not path:
        return plan_survey(position, free, hits, budget_m, radius, view_range_m=view_range_m,
                           sensor_height_m=sensor_height_m, view_model=view_model,
                           excluded_goals=excluded_goals, reobserve=reobserve,
                           previous=dict(previous, **resume, survey_resume=None),
                           prefer_conflicts=prefer_conflicts, max_goal_distance_m=max_goal_distance_m,
                           verification_view_model=verification_view_model, verification_score=verification_score,
                           verification_refine=verification_refine, early_verification=early_verification)
    # A newly disputed cell can lose its last useful local view while a distant
    # verification goal is retained. Take a one-section observation opportunity
    # only when its estimated confirmation rate is better, and the original
    # goal still fits after reserving a whole section. Keep that goal to resume.
    early = early_verification and kind == "unknown" and goal not in serviced
    if retained and (kind == "conflicts" or early) and verification_score is not None and not resume and not followup:
        newly_blocked = set(reobserve).intersection(map(tuple, previous.get("free", ())))
        if newly_blocked:
            _, local = plan(position, free, hits, min(budget_m, goal_budget), radius,
                            view_range_m=view_range_m, sensor_height_m=sensor_height_m,
                            view_model=verification_view, revisit_visible=True, require_clear_descent=True,
                            excluded_goals=excluded_goals, observation_targets=newly_blocked,
                            observation_score=verification_score, observation_refine=verification_refine)
            if local:
                local_targets = verified_view(local[-1], newly_blocked, free - hits,
                                                  view_range_m, sensor_height_m)
                local_distance = sum(math.dist(a, b) for a, b in zip(local, local[1:]))
                retained_distance = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
                local_score = verification_score(local[-1], local_targets, local_distance)
                _, onward = plan(local[-1], free, hits, max(0.0, goal_budget - budget_m), radius,
                                 target_goal=goal, require_clear_descent=True)
                if (onward and local_score[0] > 0 and
                        (early or local_score > verification_score(goal, remaining, retained_distance))):
                    resume = dict(survey_goal_m=goal, survey_kind=kind,
                                  survey_target_voxels=sorted(remaining))
                    if early:
                        serviced.add(goal)
                    path, goal, targets, retained, kind = local, local[-1], local_targets, False, "conflicts"
    # Arrival alone may leave a target disputed, for example after a new hit
    # reset its separated-view evidence during the hold. Allow one achievable
    # local second view, then give exploration its normal priority again.
    if (not path and goal and kind == "conflicts" and unfinished_verification
            and math.dist(position, goal) <= 0.15 and not followup
            and verification_score is not None):
        _, local = plan(position, free, hits, min(budget_m, goal_budget), radius,
                        view_range_m=view_range_m, sensor_height_m=sensor_height_m,
                        view_model=verification_view, revisit_visible=True, require_clear_descent=True,
                        excluded_goals=excluded_goals, observation_targets=unfinished_verification,
                        observation_score=verification_score, observation_refine=verification_refine)
        if local:
            local_targets = verified_view(local[-1], unfinished_verification, free - hits,
                                              view_range_m, sensor_height_m)
            local_distance = sum(math.dist(a, b) for a, b in zip(local, local[1:]))
            if verification_score(local[-1], local_targets, local_distance)[0] > 0:
                path, goal, targets, followup = local, local[-1], local_targets, True
    if not path:
        followup = False
        groups = [("unknown", unknown_frontiers(free, hits)), ("conflicts", set(reobserve))]
        # Once verification starts, follow a completed conflict goal with an
        # exploration goal so a few unseen cells cannot be starved indefinitely.
        if prefer_conflicts and previous.get("survey_kind") != "conflicts":
            groups.reverse()
        outcome = "no_frontier_within_budget"
        for kind, targets in groups:
            if not targets:
                continue
            options["view_model"] = verification_view if kind == "conflicts" else view_model
            options["observation_score"] = verification_score if kind == "conflicts" else None
            options["observation_refine"] = verification_refine if kind == "conflicts" else None
            outcome, path = plan(position, free, hits, goal_budget, radius, excluded_goals=excluded_goals,
                                 observation_targets=targets, **options)
            if path or outcome != "no_frontier_within_budget":
                break
        if not path:
            return outcome, (), (dict(survey_exploration_detours=sorted(serviced)) if serviced else {})
        goal = path[-1]
        selected_view = verified_view if kind == "conflicts" else view_model
        targets = selected_view(goal, targets, free - hits, view_range_m, sensor_height_m)
    distance = 0.0
    last = 0
    for index, (start, end) in enumerate(zip(path, path[1:]), 1):
        step = math.dist(start, end)
        if distance + step > budget_m + 1e-12:
            break
        distance += step
        last = index
    if not last:
        return "no_route_within_budget", (), (dict(survey_exploration_detours=sorted(serviced)) if serviced else {})
    section = path[:last + 1]
    survey = dict(
        survey_goal_m=goal, survey_kind=kind, survey_target_voxels=sorted(targets),
        survey_goal_retained=retained, survey_transit=len(section) < len(path),
        survey_goal_budget_m=max_goal_distance_m,
        survey_full_route_distance_m=sum(math.dist(a, b) for a, b in zip(path, path[1:])))
    if resume:
        survey["survey_resume"] = resume
        if resume["survey_kind"] == "unknown":
            survey["survey_exploration_detour"] = True
    if serviced:
        survey["survey_exploration_detours"] = sorted(serviced)
    if followup:
        survey["survey_followup"] = True
    return "route_proposed", section, survey


def visible_frontiers(position: Point3, frontiers: set[Voxel], free: set[Voxel],
                      range_m: float, sensor_height_m: float) -> set[Voxel]:
    """Estimate visibility from a level hover that can turn through all headings."""
    origin = (position[0], position[1], position[2] + sensor_height_m)
    visible = set()
    for voxel in frontiers:
        target = center(voxel)
        dx, dy, dz = (b - a for a, b in zip(origin, target, strict=True))
        if math.hypot(dx, dy, dz) > range_m or abs(dz) > math.hypot(dx, dy) * math.tan(math.radians(75)):
            continue
        if grid_cells_along(origin, target) - {voxel} <= free:
            visible.add(voxel)
    return visible


def visible_top_faces(position: Point3, targets, free: set[Voxel],
                      range_m: float, sensor_height_m: float) -> set[Voxel]:
    """Predict views of raised faces from above, excluding near-horizontal rays."""
    origin = (position[0], position[1], position[2] + sensor_height_m)
    visible = set()
    min_normal_fraction = 0.35
    max_elevation_slope = math.tan(math.radians(75))
    for cell in targets:
        x, y, _ = center(cell)
        surface = (x, y, cell[2] * CELL_SIZE_M)
        drop = origin[2] - surface[2]
        horizontal = math.hypot(x - origin[0], y - origin[1])
        distance = math.hypot(horizontal, drop)
        if (drop > 0 and min_normal_fraction * distance <= drop <= horizontal * max_elevation_slope
                and distance <= range_m and grid_cells_along(origin, surface) - {cell} <= free):
            visible.add(cell)
    return visible


def replay_plans(beams: Path, poses: Path, output: Path, budget_m: float,
                 tracking_reserve_m: float = 0.0, lower_beams: Path | None = None) -> Counter[str]:
    trajectory = read_trajectory(poses)
    pose_times = [time for time, _ in trajectory]
    if not pose_times:
        raise ValueError("no vehicle poses in capture")

    output.mkdir(parents=True, exist_ok=True)
    outcomes: Counter[str] = Counter()
    free, hits = set(), set()
    next_checkpoint = 0
    previous_time = -1
    with (output / "decisions.csv").open("w", newline="", encoding="utf-8") as log, \
         (output / "proposals.csv").open("w", newline="", encoding="utf-8") as routes:
        decisions, waypoints = csv.writer(log), csv.writer(routes)
        decisions.writerow(("scan_time_ns", "pose_time_ns", "x_m", "y_m", "z_m", "outcome",
                            "known_free_voxels", "return_voxels", "route_distance_m",
                            "start_unknown_voxels", "start_return_voxels"))
        waypoints.writerow(("scan_time_ns", "waypoint_index", "x_m", "y_m", "z_m"))
        for time, new_free, new_hits in combined_evidence(beams, min_sensor_height=0.8, lower_beams=lower_beams):
            if time <= previous_time:
                raise ValueError("beam scans must have strictly increasing timestamps")
            previous_time = time
            free.update(new_free)
            hits.update(new_hits)
            if time < next_checkpoint:
                continue
            next_checkpoint = time + 1_000_000_000
            index = bisect_left(pose_times, time)
            closest = min(range(max(0, index - 1), min(len(pose_times), index + 1)),
                          key=lambda i: abs(pose_times[i] - time))
            pose_time, position = trajectory[closest]
            if abs(pose_time - time) > MAX_SKEW_NS:
                outcome, path = "no_matching_pose", ()
            else:
                outcome, path = plan(position, free, hits, budget_m, AIRFRAME_RADIUS_M + tracking_reserve_m)
            distance = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
            envelope = swept_cells(position, position, AIRFRAME_RADIUS_M + tracking_reserve_m)
            decisions.writerow((time, pose_time, *position, outcome, len(free - hits), len(hits), distance,
                                len(envelope - (free | hits)), len(envelope & hits)))
            for i, point in enumerate(path):
                waypoints.writerow((time, i, *point))
            outcomes[outcome] += 1
    if not outcomes:
        raise ValueError("no scans at or above the replay height threshold")
    return outcomes


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("beams", type=Path)
    parser.add_argument("poses", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--distance-budget", type=float, default=3.0, help="meters per proposed route")
    parser.add_argument("--tracking-reserve", type=float, default=0.0, help="extra clearance beyond the airframe, in meters")
    parser.add_argument("--lower-beams", type=Path)
    args = parser.parse_args()
    if not math.isfinite(args.distance_budget) or args.distance_budget <= 0:
        parser.error("--distance-budget must be positive and finite")
    if not math.isfinite(args.tracking_reserve) or args.tracking_reserve < 0:
        parser.error("--tracking-reserve must be finite and nonnegative")
    try:
        outcomes = replay_plans(args.beams, args.poses, args.output, args.distance_budget, args.tracking_reserve,
                                args.lower_beams)
    except (OSError, KeyError, ValueError) as error:
        parser.exit(1, f"3D frontier replay failed: {error}\n")
    print(f"Evaluated {sum(outcomes.values())} checkpoints with a {args.distance_budget:g} m route budget.")
    for outcome, count in outcomes.most_common():
        print(f"{outcome.replace('_', ' ')}: {count}")


if __name__ == "__main__":
    main()
